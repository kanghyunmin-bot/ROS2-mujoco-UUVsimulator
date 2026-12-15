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
