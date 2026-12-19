"""Exercise the immediate JSON lockstep path without sockets or firmware."""
import os
from pathlib import Path
from types import SimpleNamespace
import sys

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "uuv_mujoco"))

from bridge.sitl_initialization import initialize_sensor_replay_state
from bridge.sitl_json_payload import _payload_from_state
from bridge.sitl_json_replay_reply import _send_immediate_sensor_replay_reply
from bridge.sitl_json_servo_packet_state import record_json_servo_frame_state
from bridge.sitl_replay import SensorReplayFrame
from bridge.sitl_sensor_replay_clock import _sensor_replay_clock_time_s
from bridge.sitl_sensor_replay_frame_policy import _sensor_replay_frame_at
from bridge.sitl_sensor_replay_state import _remember_sensor_replay_frame, mark_sensor_replay_input_seen
from bridge.sitl_sensor_replay_status_runtime import sensor_replay_status


PREFIX = "ROS2_UUV_SITL_SENSOR_REPLAY_"


class Replay:
    _sitl_cmd_debug = False
    sitl_sock = True
    _bar30_surface_pressure_pa = 101325.0
    _bar30_water_density = 1000.0
    _bar30_gravity = 9.81
    _sensor_replay_clock_time_s = _sensor_replay_clock_time_s
    _sensor_replay_frame_at = _sensor_replay_frame_at
    _remember_sensor_replay_frame = _remember_sensor_replay_frame
    _payload_from_state = _payload_from_state

    def _send_external_nav(self, time_s, *args):
        self.nav_s = time_s

    def _enforce_extnav_contract(self):
        pass

    def _send_sitl_json_payload(self, payload, **kwargs):
        assert payload["timestamp"] == self.nav_s
        self.packet = payload

    def tick(self, count, header=401):
        record_json_servo_frame_state(self, SimpleNamespace(frame_count=count, frame_rate_hz=header))
        _send_immediate_sensor_replay_reply(self, 100.0, count)
        return self.packet


def sample(t):
    return SensorReplayFrame(
        t, np.full(3, t), np.zeros(3), np.array([1.0, 0, 0, 0]),
        t, 101325.0 + t * 9810, np.array([0.0, 0.0, t]), np.zeros(3), -t, None,
    )


def setup_clock(monkeypatch, hz="400", clock="servo_frame", mode="lockstep", reply="1", data=True, rc=False, invalid=None):
    monkeypatch.delenv("ROS2_UUV_SITL_JSON_SERVO_FALLBACK", raising=False)
    for key in list(os.environ):
        if key.startswith(PREFIX):
            monkeypatch.delenv(key)
    monkeypatch.setenv("ROS2_UUV_SITL_JSON_TIMING_MODE", mode)
    monkeypatch.setenv(PREFIX + "CLOCK", clock)
    monkeypatch.setenv(PREFIX + "IMMEDIATE_REPLY", reply)
    if hz is not None:
        monkeypatch.setenv(PREFIX + "SERVO_HZ", hz)
    if rc:
        monkeypatch.setenv(PREFIX + "START_ON_RC", "1")
        monkeypatch.setenv(PREFIX + "START_DELAY_S", "0.01")
        monkeypatch.setenv(PREFIX + "TIME_OFFSET_S", "0.35")
    if invalid:
        monkeypatch.setenv(*invalid)
    frames = [sample(0.0), sample(60.0)] if data else []
    monkeypatch.setattr("bridge.sitl_initialization.load_sensor_replay_frames", lambda **kw: frames)
    r = Replay()
    initialize_sensor_replay_state(
        r, surface_pressure_pa=101325.0, water_density=1000.0, gravity=9.81, home_alt_m=0.0,
    )
    return r


@pytest.mark.parametrize("rate", [200, 400, 800])
def test_explicit_timebase_aligns_sensor_data_nav_and_json(monkeypatch, rate):
    r = setup_clock(monkeypatch, hz=str(rate))
    assert r._sensor_replay_clock_time_s(12.0) is None
    for k in range(rate + 1):
        packet = r.tick(981 + k, rate + (1, 0, -1)[k % 3])
        assert not packet["no_lockstep"] and not packet["no_time_sync"]
        assert packet["timestamp"] == r._sensor_replay_clock_time_s(99.0) == k / rate
        assert packet["imu"]["gyro"][0] == pytest.approx(k / rate)
    status = sensor_replay_status(r)
    assert status["json_frame_rate_hz"] == rate + (1, 0, -1)[rate % 3]
    assert status["servo_clock_hz"] == rate


def test_rc_trigger_delays_data_without_rewinding_clock(monkeypatch):
    r = setup_clock(monkeypatch, rc=True)
    for k in range(16):
        if k == 6:
            mark_sensor_replay_input_seen(r)
        packet = r.tick(127 + k)
        assert packet["timestamp"] == k / 400
        assert packet["position"][2] == pytest.approx(0.0 if k < 10 else 0.35 + (k - 10) / 400)
        assert r._sensor_replay_ready == (k >= 10)


def test_unset_preserves_header_time_sim_time_and_duplicate_handling(monkeypatch):
    r = setup_clock(monkeypatch, hz=None)
    r.tick(27)
    assert r.tick(28)["timestamp"] == 1 / 401
    r.tick(28)
    assert r._sensor_replay_immediate_send_counter == 2
    sim = setup_clock(monkeypatch, hz=None, clock="sim_time", mode="async", reply="0")
    assert sim._sensor_replay_clock_time_s(5.125) == 5.125


@pytest.mark.parametrize("option", [
    {"hz": x} for x in ("-1", "0", "", "nan", "1.5", "65536", "1e2", "4_00", "１２３")
] + [{"clock": "sim_time"}, {"mode": "async"}, {"reply": "0"}, {"data": False}])
def test_invalid_or_incompatible_clock_fails_at_setup(monkeypatch, option):
    with pytest.raises(ValueError, match="SERVO_HZ"):
        setup_clock(monkeypatch, **option)


@pytest.mark.parametrize("count,header", [(4, 401), (5, 400), (7, 400), (6, 0), (6, 250), (6, 402)])
def test_bad_packet_does_not_update_clock_or_emit(monkeypatch, count, header):
    r = setup_clock(monkeypatch)
    r.tick(5)
    with pytest.raises(ValueError):
        r.tick(count, header)
    assert r._sitl_json_latest_frame_count == 5
    assert r._sitl_json_latest_frame_rate_hz == 401
    assert r._sensor_replay_immediate_send_counter == 1
    with pytest.raises(ValueError):
        r.tick(6)
    assert not sensor_replay_status(r)["ready"]
    assert r._sensor_replay_immediate_send_counter == 1


def test_exact_decimal_start_is_not_one_tick_late(monkeypatch):
    r = setup_clock(monkeypatch, rc=True)
    r._sensor_replay_start_delay_s = 0.2
    for k in range(121):
        if k == 40:
            mark_sensor_replay_input_seen(r)
        reply = r.tick(50 + k)
        assert r._sensor_replay_ready == (k == 120)
    assert reply["position"][2] == pytest.approx(0.35)


@pytest.mark.parametrize("setting", [
    ("ROS2_UUV_SITL_JSON_SERVO_FALLBACK", "0"),
    (PREFIX + "START_DELAY_S", "-0.1"),
    (PREFIX + "START_DELAY_S", "nan"),
    (PREFIX + "TIME_OFFSET_S", "-inf"),
    (PREFIX + "REAL_START_S", "mistyped"),
])
def test_incompatible_source_and_invalid_timing(monkeypatch, setting):
    with pytest.raises(ValueError, match="SERVO_HZ"):
        setup_clock(monkeypatch, invalid=setting)


def test_poll_thread_cannot_resume_failed_clock(monkeypatch):
    import struct
    from threading import Lock

    from bridge.ros2_sitl_poll_thread import sitl_poll_loop
    from bridge.sitl_json_servo_endpoint import _poll_servo_endpoint
    from bridge.sitl_json_servo_poll_loop import poll_servo
    from sim.transport.json_servo import JSON_SERVO_MAGIC_16, decode_json_servo_packet

    r = setup_clock(monkeypatch)
    pending = [5, 5, 6, 7]
    applied = []

    def receive(_budget):
        raw = struct.pack("<HHI16H", JSON_SERVO_MAGIC_16, 401, pending.pop(0), *([1500] * 16))
        return [(decode_json_servo_packet(raw), ("127.0.0.1", 12345))]

    r._json_servo_receiver = SimpleNamespace(socket=True, receive_packets=receive)
    r._sitl_client_addr = r._sitl_mav = None
    r._sitl_first_servo_wall = 0.0
    r._sitl_no_client_warn_interval_s = 2.0
    r._sitl_json_poll_budget = 1
    r._sitl_next_command_poll_wall = r._sitl_next_mavlink_poll_wall = float("inf")
    r._service_auto_ready_sequence = r._service_plant_replay_timeout = lambda t: None
    r._send_neutral_rc_keepalive = lambda t: None
    r._handle_pwm_values = lambda *args, **kwargs: applied.append(r._sitl_json_latest_frame_count)
    r._send_immediate_sensor_replay_reply = lambda wall, count: _send_immediate_sensor_replay_reply(r, wall, count)
    r._poll_servo_endpoint = lambda: _poll_servo_endpoint(r)
    r.poll_servo = lambda: poll_servo(r)
    budget = iter(range(8))
    bridge = SimpleNamespace(
        _sitl_poll_thread_hz=10000, _sitl_transport_lock=Lock(), _sitl_transport=r,
        _sitl_poll_stop=SimpleNamespace(is_set=lambda: not pending or next(budget, None) is None),
    )
    sitl_poll_loop(bridge)
    assert applied == [5]
    assert r._sensor_replay_immediate_send_counter == 1
    assert not sensor_replay_status(r)["ready"]
    assert "discontinuous" in sensor_replay_status(r)["servo_clock_error"]
    for callback in (r.poll_servo, r._poll_servo_endpoint, lambda: r.tick(6),
                     lambda: r._sensor_replay_frame_at(1.0)):
        with pytest.raises(ValueError, match="discontinuous"):
            callback()
    assert r._sensor_replay_immediate_send_counter == 1
    assert pending == [6, 7]
    assert setup_clock(monkeypatch).tick(6)["timestamp"] == 0
