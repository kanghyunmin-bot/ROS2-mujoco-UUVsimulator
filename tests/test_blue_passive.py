"""Conservation checks concern passive rigid-body energy, excluding buoyancy work."""
import pytest

from tools.blue_passive import coast
from tools.vehicle_trial import DT


def test_reject_active_or_unmatched_runs():
    with pytest.raises(ValueError):
        coast("cycle", DT)
    with pytest.raises(ValueError):
        coast("rest", 2*DT)


@pytest.mark.parametrize("dt", (DT, DT/2))
def test_submerged_coast_loses_energy_without_contact(dt):
    states, info = coast("decay", dt, duration=.2)
    assert states.shape == (21, 13)
    assert info["contact_steps"] == 0
    assert 0 < info["final_j"] < info["initial_j"]


def test_station_and_replay_agree_on_motor_axes():
    from tools.blue_passive import motor_geometry

    motors = motor_geometry()
    assert [row["name"] for row in motors] == ["yaw_rf", "yaw_lf", "yaw_rr", "yaw_lr", "ver_rf", "ver_lf"]
    assert [row["force_axis_flu"][2] for row in motors] == [0., 0., 0., 0., -1., -1.]
