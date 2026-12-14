"""Small synthetic checks of the offline CPU reference experiment."""
import numpy as np
import pytest

from tools.check_cpu_reference import displacement_sweep, motor_trace, table_comparison, write_svg


def test_motor_step_timestep_consistency_reversal_and_immersion():
    step = lambda t: 1500. if t < .1 else 1700.
    results = [motor_trace(dt, step, .2)[-1] for dt in (.001, .002)]
    assert results[0]["rpm"] == pytest.approx(results[1]["rpm"], rel=1.e-12)
    assert results[0]["thrust_n"] == pytest.approx(results[1]["thrust_n"], rel=1.e-12)
    reversal = motor_trace(.001, lambda t: 1700. if t < .1 else 1300., .2)
    assert reversal[99]["rpm"] > 0 and reversal[-1]["rpm"] < 0
    wet = motor_trace(.01, lambda t: 1700., .2, immersion=1.)[-1]
    half = motor_trace(.01, lambda t: 1700., .2, immersion=.5)[-1]
    assert half["thrust_n"] == pytest.approx(wet["thrust_n"] / 2.)
    with pytest.raises(ValueError):
        motor_trace(.003, step, .2)


def test_measured_table_columns_and_voltage_coverage():
    rows = table_comparison()
    assert {r["voltage_v"] for r in rows} == {10., 12., 14., 16., 18., 20.}
    # Stored RPM contains duplicate knots at a few PWM values. Report residuals
    # rather than assuming the inverse interpolation reproduces every table row.
    assert all(np.isfinite(list(row.values())).all() for row in rows)
    reverse = [row for row in rows if row["pwm_us"] == 1300.]
    assert len(reverse) == 6
    assert all(row["model_rpm"] < 0 and row["table_rpm"] < 0 for row in reverse)
    assert all(row["model_rpm"] == pytest.approx(row["table_rpm"], rel=1.e-10) for row in reverse)
    assert all(abs(row["model_thrust_n"]) > 0 for row in rows if abs(row["pwm_us"] - 1500) >= 100)


def test_sealed_proxy_normalization_and_roll_restoring():
    rows, info = displacement_sweep(angles=(-.3, .3), heights=[-.5, .5])
    assert info["parts"] == 8
    for row in rows:
        if row["origin_z_m"] < 0:
            assert row["submerged_fraction"] == pytest.approx(1.)
            assert row["normalized_wet_m3"] == pytest.approx(info["neutral_volume_m3"])
            assert row["roll_moment_nm"] * row["roll_rad"] < 0.
        else:
            assert row["submerged_fraction"] == 0.
            assert row["buoyancy_n"] == 0.


def test_svg_contains_labeled_vector_data(tmp_path):
    path = tmp_path / "plot.svg"
    write_svg(path, [("Case A", [(0., 1.), (1., 2.)])], "Time [s]", "Force [N]", "Example")
    content = path.read_text()
    assert "<svg" in content and "<polyline" in content
    assert "Force [N]" in content and "Case A" in content
