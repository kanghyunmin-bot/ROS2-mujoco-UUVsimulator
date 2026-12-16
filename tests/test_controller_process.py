"""Controller contracts with a local UDP peer and no firmware or plant model."""
import multiprocessing as mp
import os
import socket
import struct
import time
from types import SimpleNamespace

import numpy as np
import pytest


@pytest.fixture
def local(monkeypatch):
    for key in tuple(os.environ):
        if key.startswith(("UUV_", "ROS2_UUV_", "SITL_")):
            monkeypatch.delenv(key)
    monkeypatch.setenv("ROS2_UUV_SITL_LOOPBACK_ONLY", "1")
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as udp:
        udp.bind(("127.0.0.1", 0))
        udp.settimeout(2.)
        config = dict(
            sitl_ip="127.0.0.1", sitl_port=0, sitl_send_port=udp.getsockname()[1],
            sitl_mavlink_endpoint=f"udpin:127.0.0.1:{_port()}", sitl_mavlink_servo_hz=20.,
            sitl_mavlink_target_sysid=0, sitl_mavlink_target_compid=0,
            sitl_mavlink_source_sysid=255, sitl_mavlink_source_compid=190,
            enu_to_ned=np.eye(3), surface_pressure_pa=101325., water_density=1000.,
            gravity=9.81, home_alt_m=0., rangefinder_max_m=30., command_debug=False,
        )
        yield udp, config


def _port():
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as udp:
        udp.bind(("127.0.0.1", 0))
        return udp.getsockname()[1]


def _frame(stamp, optional):
    from sim.controller import Feedback

    return Feedback(stamp, np.array([-.015, .17, np.nextafter(.1, 1.)]),
                    np.array([-.0, -9.81, 1.2]), np.array([.6, .8, 0., 0.]),
                    np.array([1.1, -2.2, 9.9]), np.array([3., 4., -1.]), 2.354, -2.2,
                    103123.4 if optional else None, 103125. if optional else None,
                    0. if optional else None, np.array([5., 6., 7.]) if optional else None)


def test_frame_preserves_optional_values_and_owns_memory():
    from bridge.ardusub_exchange import FRAME, send_frame, store_frame

    for optional in [True, False]:
        slot = bytearray(FRAME.size)
        sample = _frame(.0125, optional)
        store_frame(slot, sample)
        sample.gyro[:] = 12
        frames = []
        send_frame(slot, SimpleNamespace(send_state=lambda *a, **k: frames.append((a, k))))
        (stamp, gyro, acc, vertical, quat), extras = frames[0]
        expected = _frame(.0125, optional)
        assert stamp == expected.stamp
        for actual, vector in [(gyro, expected.gyro), (acc, expected.acceleration),
                               (quat, expected.quaternion), (vertical.pos_ned, expected.position),
                               (vertical.vel_ned, expected.velocity),
                               (vertical.extnav_pos_ned, expected.external_position)]:
            np.testing.assert_array_equal(actual, vector)
        assert (vertical.depth_m, vertical.alt_m, vertical.pressure_pa) == (
            expected.depth, expected.altitude, expected.pressure)
        assert extras == dict(pressure_pa=expected.barometer, rangefinder_distance_m=expected.rangefinder)


def test_same_wire_bytes_and_servo_exchange(local):
    from bridge.ardusub_controller import ArduSubController
    from bridge.sitl_transport import SitlTransport
    from bridge.sitl_types import VerticalEstimate
    from sim.scheduling import Calendar

    peer, config = local
    clock = Calendar("phased")
    samples = []
    for tick in [*range(40), 39, *range(20)]:
        stamp = (tick + 1) / 2000
        if clock.slot(stamp) & clock.FCU:
            samples.append(_frame(stamp, len(samples) % 2))
    assert len(samples) == 12 and clock.epoch == 1
    inline = SitlTransport(model=None, **config)
    expected = []
    try:
        for s in samples:
            vertical = VerticalEstimate(s.depth, s.pressure, s.position, s.velocity,
                                        s.altitude, s.external_position)
            inline.send_state(s.stamp, s.gyro, s.acceleration, vertical, s.quaternion,
                              rangefinder_distance_m=s.rangefinder, pressure_pa=s.barometer)
            expected.append(peer.recv(4096))
    finally:
        inline.shutdown()

    controller = ArduSubController(config, 100.)
    try:
        assert controller.worker.pid != os.getpid()
        for s, packet in zip(samples, expected, strict=True):
            controller.publish(s)
            with pytest.raises(RuntimeError, match="overwrite"):
                controller.publish(s)
            with pytest.raises(RuntimeError, match="Unfinished"):
                controller.before_step()
            controller.finish()
            actual, target = peer.recvfrom(4096)
            assert actual == packet
        assert controller.sent == len(samples)
        assert not controller.mavlink_telemetry_status()["vehicle_armed"]
        for channels, magic in [(16, 18458), (32, 29569)]:
            started = time.monotonic()
            peer.sendto(struct.pack(f"<HHI{channels}H", magic, 400, 10, *([1675]*channels)), target)
            command = None
            while command is None and time.monotonic() - started < 2.:
                time.sleep(.001)
                command = controller.before_step()
            assert command is not None and started <= command.received_at <= time.monotonic()
            assert command.pwm == [1500]*channels  # disarmed
            assert controller.before_step() is None
    finally:
        controller.shutdown()
        controller.shutdown()
    assert controller.worker.exitcode == 0


def test_worker_death_stops_the_plant(local):
    from bridge.ardusub_controller import ArduSubController

    controller = ArduSubController(local[1], 100.)
    try:
        controller.worker.kill()
        controller.worker.join(2.)
        with pytest.raises(RuntimeError, match="stopped"):
            controller.before_step()
    finally:
        controller.shutdown()
    assert not controller.worker.is_alive()


def test_latest_command_preserves_age_and_does_not_refresh_on_heartbeat():
    from bridge.ardusub_exchange import LatestCommand
    from sim.runtime.sitl_servo_state import SitlServoRuntime

    transport = SimpleNamespace(vehicle_armed=True, vehicle_mode="MANUAL")
    ctx = mp.get_context("spawn")
    writer, reader = LatestCommand(ctx), LatestCommand(ctx)
    reader.lock, reader.slot = writer.lock, writer.slot
    writer.update(transport, (1., [1400]*16))
    writer.update(transport, (2., [1700]*16))
    command = reader.read()
    assert command.pwm == [1700]*16 and reader.armed and reader.mode == "MANUAL"
    transport.vehicle_armed = False
    writer.update(transport, None)
    assert reader.read() is None and not reader.armed
    runtime = SitlServoRuntime.create(all_thruster_names=["t"], raw_map=["t"],
                                      servo_signs=[1.], sitl_servo_scale=1.)
    runtime.on_packet(command.pwm, received_at=command.received_at)
    targets = {}
    assert not runtime.apply_to_targets(targets, now_wall=2.1, timeout_s=.8)
    assert targets["t"] == .5
    assert runtime.apply_to_targets(targets, now_wall=3., timeout_s=.8)
    assert targets["t"] == 0.
    transport.vehicle_armed = True
    writer.update(transport, (4., [1800]*16))
    transport.vehicle_armed = False
    writer.update(transport, None)
    assert reader.read().pwm == [1500]*16


def test_process_rejects_nonlocal_or_incompatible_configuration(local, monkeypatch):
    from bridge.ardusub_controller import validate_local
    from bridge.ros2_sitl_transport_setup import create_sitl_transport_if_enabled

    _, config = local
    for patch in ({"sitl_ip": "0.0.0.0"}, {"sitl_mavlink_endpoint": "udpin:0.0.0.0:1"},
                  {"sitl_mavlink_endpoint": "udpout:127.0.0.1:1"}):
        with pytest.raises(ValueError):
            validate_local({**config, **patch})
    for name in ("UUV_LOCAL_PLANT_FD", "ROS2_UUV_QGC_MAVLINK_RELAY_ENABLE",
                 "ROS2_UUV_SITL_ALLOW_DIRECT_CMD", "ROS2_UUV_SITL_COMMAND_MAVLINK_ENDPOINT"):
        monkeypatch.setenv(name, "1")
        with pytest.raises(ValueError):
            validate_local(config)
        monkeypatch.delenv(name)
    bridge = SimpleNamespace(_use_rigid_sensors=True)
    options = {k: v for k, v in config.items() if k.startswith("sitl_")}
    for mode in ("process", "typo"):
        monkeypatch.setenv("UUV_CONTROLLER", mode)
        with pytest.raises(ValueError):
            create_sitl_transport_if_enabled(bridge, enable_sitl=True, **options)


def test_failed_send_cannot_advance_feedback(local):
    from bridge.ardusub_controller import ArduSubController

    controller = ArduSubController(local[1], 100.)
    try:
        sample = _frame(.0125, False)
        sample.gyro[0] = np.nan
        controller.publish(sample)
        with pytest.raises(RuntimeError, match="count mismatch"):
            controller.finish()
        assert controller.sent == 0
        with pytest.raises(RuntimeError, match="Unfinished"):
            controller.before_step()
    finally:
        controller.shutdown()


def test_fcu_join_before_next_tick_even_on_observation_failure(monkeypatch):
    from bridge import ros2_bridge_publish
    from sim.scheduling import Calendar

    events = []
    controller = SimpleNamespace(finish=lambda: events.append("finish"))
    bridge = SimpleNamespace(
        enable_sitl=True, schedule=Calendar("phased"), controller=controller, _sitl_transport=controller,
        _build_and_send_sitl_sensor_snapshot=lambda data: events.append("submit") or object(),
    )

    def observe(*args, **kwargs):
        events.append("observe")
        if len(events) > 3:
            raise RuntimeError("observation failed")

    bridge.native_sensors = SimpleNamespace()
    monkeypatch.setattr(ros2_bridge_publish, "publish_snapshot", observe)
    for tick in range(1, 6):
        ros2_bridge_publish.publish(bridge, SimpleNamespace(time=tick / 2000))
    assert events == ["submit", "observe", "finish"]
    with pytest.raises(RuntimeError, match="observation failed"):
        ros2_bridge_publish.publish(bridge, SimpleNamespace(time=.003))
    assert events == ["submit", "observe", "finish"] * 2


def test_short_servo_packet_clears_unmapped_commands_and_retains_clamps():
    from sim.runtime.sitl_servo_packet_apply import apply_servo_packet

    names = tuple("abcdef")
    runtime = SimpleNamespace(all_thruster_names=names, cmd_norm=dict.fromkeys(names, 1.),
                              pwm_values=[1600] * 6, raw_map=names, last_wall={},
                              servo_signs=(-2., 2., 1., 1., 1., 1.))
    apply_servo_packet(runtime, [1800, 1901, 65535, 0, 1400], received_at=3.)
    assert runtime.cmd_norm == dict(a=-1., b=1., c=0., d=0., e=-.25, f=0.)
    assert runtime.pwm_values == [1800, 1901, 65535, 0, 1400, 1500]
    assert runtime.last_wall["value"] == 3.
