"""Independent feature ablations retain existing coefficient provenance."""
import importlib.util
from pathlib import Path

spec = importlib.util.spec_from_file_location(
    "axis_ablation_accuracy", Path(__file__).resolve().parents[1] / "tools/axis_ablation_accuracy.py")
ablation = importlib.util.module_from_spec(spec)
spec.loader.exec_module(ablation)


def test_one_factor_damping_ablation_does_not_invent_added_mass():
    standard = ablation.cal.candidates()["standard"]
    profiles = ablation.build_candidates(standard, standard, ["sealed_fixture"])
    reduced = profiles["translation_damping_only"]
    assert reduced["linear_damping_angular"] == [0., 0., 0.]
    assert reduced["quadratic_damping_angular"] == [0., 0., 0.]
    assert reduced["quadratic_damping_linear"] == standard["quadratic_damping_linear"]
    assert reduced["added_mass_linear"] == standard["added_mass_linear"]
    assert profiles["inflow_prior"]["thruster_inflow"]["calibration_status"] == "uncalibrated_prior"
    assert profiles["sealed_displacement"]["displacement_geoms"] == ["sealed_fixture"]
    assert "thruster_inflow" not in standard


def test_instant_motor_preserves_signed_target_without_invented_tau():
    assert ablation.instant_response(100., -200., .001, .04, .06) == -200.
