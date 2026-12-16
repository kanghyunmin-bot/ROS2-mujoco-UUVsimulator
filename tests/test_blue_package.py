"""Offline guards for the six-output application qualification."""
import pytest

from tools.blue_package import check_frame, read_params


def standard():
    return {"FRAME_CONFIG": 1, **{f"SERVO{i}_FUNCTION": i + 32 if i <= 6 else 0 for i in range(1, 17)}}


def test_parameter_exports(tmp_path):
    path = tmp_path / "flight.params"
    values = standard()
    values["SERVO8_FUNCTION"] = 7
    path.write_text("# flight\n" + "".join(f"{k},{v}\n" for k, v in values.items()))
    check_frame(read_params(path))
    path.write_text(path.read_text() + "FRAME_CONFIG,2\n")
    with pytest.raises(ValueError, match="duplicate"):
        read_params(path)


@pytest.mark.parametrize("changes", [
    {"FRAME_CONFIG": 2, "SERVO7_FUNCTION": 39, "SERVO8_FUNCTION": 40},
    {"SERVO1_FUNCTION": 34, "SERVO2_FUNCTION": 33},
    {"SERVO9_FUNCTION": 33}, {"SERVO17_FUNCTION": 82}, {"SERVO6_FUNCTION": 38.5},
])
def test_incompatible_or_ambiguous_motor_mapping(changes):
    with pytest.raises(ValueError):
        check_frame({**standard(), **changes})


def test_missing_channel_is_not_assumed_disabled():
    values = standard()
    del values["SERVO16_FUNCTION"]
    with pytest.raises(ValueError):
        check_frame(values)


@pytest.mark.parametrize("local, expected", [(False, "0.0.0.0"), (True, "127.0.0.1")])
def test_isolate_json_servo_socket(monkeypatch, local, expected):
    from types import SimpleNamespace
    from bridge import sitl_transport_json_config as config

    monkeypatch.setenv("ROS2_UUV_SITL_LOOPBACK_ONLY", str(int(local)))
    monkeypatch.setattr(config, "JsonServoReceiver", lambda **kwargs: SimpleNamespace(socket=None, **kwargs))
    state = SimpleNamespace()
    config.initialize_json_servo_transport(state, sitl_ip="127.0.0.1", sitl_port=15802, sitl_send_port=15803)
    assert state._json_servo_receiver.listen_addr == (expected, 15802)
    if local:
        with pytest.raises(ValueError, match="loopback"):
            config.initialize_json_servo_transport(state, sitl_ip="192.0.2.1", sitl_port=15802, sitl_send_port=15803)


def test_sitl_directions_are_independent_of_channel_assignment():
    from tools.blue_package import check_standard_sitl

    values = dict(standard(), AHRS_ORIENTATION=0, SIM_RC_FAIL=1)
    for i in range(1, 7):
        values[f"MOT_{i}_DIRECTION"] = 1
        values[f"SERVO{i}_REVERSED"] = 0
    check_standard_sitl(values)
    for key in ("MOT_2_DIRECTION", "SERVO4_REVERSED", "AHRS_ORIENTATION", "SIM_RC_FAIL"):
        for bad in (None, True, -1, 0.5):
            with pytest.raises(ValueError, match=key):
                check_standard_sitl({**values, key: bad})
        with pytest.raises(ValueError, match=key):
            check_standard_sitl({k: v for k, v in values.items() if k != key})
