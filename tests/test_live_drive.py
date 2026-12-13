"""End-to-end invariants that do not require running ArduSub in CI."""
import socket
from types import SimpleNamespace
from unittest.mock import Mock

import mujoco
import numpy as np
import pytest

from uuv_mujoco.bridge.plant_link import PlantLink, forward_heartbeat
from uuv_mujoco.pilot import SCENE, Options, Pilot, score
from uuv_mujoco.viser_app import panel


def test_heartbeat_is_required_fresh_and_ordered():
    tx, rx = socket.socketpair(socket.AF_UNIX, socket.SOCK_DGRAM)
    with tx, rx:
        state = SimpleNamespace()
        link = PlantLink(rx)
        armed = dict(type=12, autopilot=3, base_mode=128, custom_mode=19)
        forward_heartbeat(tx, {**armed, "type": 6}, 1.)
        link.poll(state, 1.)
        assert not state._sitl_vehicle_armed
        forward_heartbeat(tx, armed, 2.)
        link.poll(state, 2.1)
        assert state._sitl_vehicle_armed and state._sitl_vehicle_mode == "MANUAL"
        forward_heartbeat(tx, {**armed, "base_mode": 0}, 3.)
        forward_heartbeat(tx, armed, 2.5)
        link.poll(state, 3.1)
        assert not state._sitl_vehicle_armed
        forward_heartbeat(tx, armed, 4.)
        link.poll(state, 4.1)
        assert state._sitl_vehicle_armed
        link.poll(state, 6.51)
        assert not state._sitl_vehicle_armed and not state._sitl_vehicle_mode


def test_visual_telemetry_opt_in_and_rate_limit():
    tx, rx = socket.socketpair(socket.AF_UNIX, socket.SOCK_DGRAM)
    with tx, rx:
        rx.setblocking(False)
        link = PlantLink(tx)
        data = SimpleNamespace(time=0., ncon=0, qpos=np.arange(13), ctrl=np.arange(6))
        link.draw(data)
        with pytest.raises(BlockingIOError):
            rx.recv(1024)
        link.render = True
        link.draw(data)
        values = np.frombuffer(rx.recv(1024), dtype="<f8")
        np.testing.assert_array_equal(values[2:15], data.qpos)
        data.time = .01
        link.draw(data)
        with pytest.raises(BlockingIOError):
            rx.recv(1024)


def test_live_vectored_forces_and_recorded_wiring(monkeypatch):
    monkeypatch.syspath_prepend(str(SCENE.parents[1]))
    from sim.runtime.vehicle_manifest import runtime_thruster_mapping

    args = SimpleNamespace(vehicle="bluerov2_standard", sitl=True)
    _, _, names, signs = runtime_thruster_mapping(args)
    m = mujoco.MjModel.from_xml_path(str(SCENE))
    motors = [m.actuator(name) for name in names]
    direction = np.array([a.gear[:3] for a in motors])
    position = np.array([m.site(a.trnid[0]).pos for a in motors])
    wrench = np.c_[direction, np.cross(position, direction)]
    # ArduSub VECTORED servo signs for forward, right, up, yaw right and roll right.
    commands = np.array([[-1,-1,1,1,0,0], [1,-1,1,-1,0,0], [0,0,0,0,-1,-1],
                         [1,-1,-1,1,0,0], [0,0,0,0,1,-1]])
    result = (commands * signs) @ wrench
    assert np.all(result[[0,1,2,3,4], [0,1,2,5,3]] * [1,-1,1,-1,1] > .1)
    assert abs(result[3,1]) < 1e-6 and abs(result[1,5]) < .025
    args.sitl = False
    assert runtime_thruster_mapping(args)[-1] == (-1, -1, 1, 1, 1, 1)
    args.pwm_layout = "dfki"
    assert runtime_thruster_mapping(args)[-1] == (-1, -1, 1, 1, -1, 1)


def test_motion_requires_every_active_motor_independent_samples_and_no_contacts():
    begin = np.zeros(21)
    begin[5] = 1
    end = begin.copy()
    end[0], end[2] = 1.56, .32
    end[-6:-2] = 2.
    pwm = [[1400,1400,1600,1600,1500,1500]]
    def valid(data):
        return score("Forward", [begin, end], data, pwm)["passed"]
    assert valid([.3]*10)
    assert not valid([.3])
    assert not valid([-.3]*10)
    assert not valid([])
    for index in (0, 1, 2, -6):
        value = end[index]
        end[index] = 1. if index == 1 else 0.
        assert not valid([.3]*10)
        end[index] = value
    pwm[0][2] = 1500
    assert not valid([.3]*10)


def test_missing_measurements_are_not_filled_from_plant():
    pilot = Pilot(Mock(), Mock(), Mock(), Options())
    pilot.frame = np.ones(21)
    pilot.latest["dvl"] = dict(valid=True, velocity_frd_m_s=[1.,2.,3.])
    row = panel(pilot)
    assert row["sensor_seq"] == [None]*4
    assert row["frd"] is None and row["attitude"] is None


def test_camera_anchor_survives_skipped_frames_and_pool_view():
    from unittest.mock import MagicMock
    from uuv_mujoco.viser_scene import PoolScene

    server = MagicMock()
    view = PoolScene(server, SCENE)
    frame = np.r_[0., 0., view.data.qpos, view.data.ctrl]
    for t, shift in [(0., 0.), (.04, .4), (.8, -.6)]:
        frame[0], frame[2] = t, shift
        view.draw(frame.copy())
        np.testing.assert_allclose(view.world.position + view.center, view.anchor)
    view.view("Pool")
    np.testing.assert_allclose(view.world.position, 0.)
    view.view("Orbit")
    np.testing.assert_allclose(view.world.position + view.center, view.anchor)


def _manual(monkeypatch):
    from uuv_mujoco import pilot as driver
    monkeypatch.setattr(driver.time, "monotonic", lambda: 10.)
    monkeypatch.setattr(driver, "_set_armed", Mock())
    p = Pilot(Mock(), Mock(), Mock(), Options())
    p.process.poll.return_value = None
    p._read_frame = Mock()
    p.last_frame = p.arrivals["vehicle"] = p.arrivals["clock"] = 10.
    p.latest["vehicle"] = dict(connected=True, armed=True)
    p.phase, p.manual, p.busy = "Manual", True, True
    p.last_input = p.last_activity = 9.8
    return p


def test_normalized_joysticks_and_release(monkeypatch):
    import json
    from uuv_mujoco.pilot import NEUTRAL
    p = _manual(monkeypatch)
    assert p.steer([1., -.5, -1., .5], 9.9)
    p.tick()
    sent = json.loads(p.link.put.call_args.args[1])
    assert [sent[k] for k in "xyzr"] == pytest.approx([.46, -.23, .33, .185])
    assert p.steer([0.]*4, 10.)
    assert p.sticks == NEUTRAL
    assert not p.steer([1.]*4, 9.98)
    assert p.sticks == NEUTRAL


@pytest.mark.parametrize("axes", ([True,0,0,0], [0,1.1,0,0], [0,0,float("nan"),0], [0,0,1], None))
def test_invalid_sticks_do_not_refresh_the_timeout(monkeypatch, axes):
    p = _manual(monkeypatch)
    assert not p.steer(axes, 9.99)
    assert not p.steer([1.]*4, 11.)
    assert p.last_input == 9.8


def test_no_browser_refresh_releases_then_disarms(monkeypatch):
    p = _manual(monkeypatch)
    from uuv_mujoco.pilot import NEUTRAL, _set_armed
    p.last_input, p.sticks = 9.74, (.4,0,.5,0)
    p.tick()
    assert p.sticks == NEUTRAL and p.phase == "Manual"
    p.last_input = 8.99
    p.tick()
    assert p.phase == "Disarming"
    _set_armed.assert_called_once_with(p.sub, False)


def test_operator_lease_and_observer_stop(monkeypatch):
    from uuv_mujoco.viser_app import Console
    from uuv_mujoco.pilot import NEUTRAL
    p = _manual(monkeypatch)
    desk = Console(p, 8765)
    desk.owner = object()
    cmd = dict(action="sticks", axes=[1.,0.,0.,0.], stamp=9.99)
    desk.command(object(), cmd)
    assert p.sticks == NEUTRAL
    desk.command(desk.owner, cmd)
    assert p.sticks[0] > 0
    desk.command(object(), {"action":"Stop"})
    p.tick()
    assert p.sticks == NEUTRAL and p.phase == "Disarming"


def test_station_restricts_origin_and_static_paths():
    from uuv_mujoco.viser_app import Console
    pytest.importorskip("websockets")
    console = Console(None, 8765)
    request = SimpleNamespace(path="/control",headers={"Host":"127.0.0.1:8765","Upgrade":"websocket",
                                                       "Origin":"http://example.org"})
    ws = SimpleNamespace(respond=lambda status, msg: status)
    assert console._request(ws, request) == 403
    request.headers["Origin"] = "http://127.0.0.1:8765"
    assert console._request(ws, request) is None
    request.headers.pop("Upgrade")
    request.path = "/../pilot.py"
    assert console._request(ws, request) == 404
