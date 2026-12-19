"""Voltage replay must preserve provenance, coverage, and replay clock alignment."""

import argparse
import hashlib
import json
import sys
from pathlib import Path

import numpy as np
import pytest

ROOT = (Path(__file__).resolve().parents[1] / "uuv_mujoco")
sys.path.insert(0, str(ROOT))

from sim.physics.thruster_performance_loader import load_thruster_performance_config
from sim.physics.thruster_performance_selector import select_thruster_performance_config
from sim.physics.thruster_voltage import (
    force_curve_at_voltage,
    load_voltage_trace,
    update_supply_voltage,
)


@pytest.fixture
def config():
    return load_thruster_performance_config(
        ROOT / "config/thruster_performance.json", requested_voltage=16, direct=True
    )


def trace_file(tmp_path, content="sim_time,voltage_v\n0,16\n1,14\n2,12\n", **overrides):
    path = tmp_path / "voltage.csv"
    path.write_text(content)
    metadata = {
        "schema": "uuv_esc_voltage/v1",
        "csv_sha256": hashlib.sha256(path.read_bytes()).hexdigest(),
        "voltage_reference": "esc_bus",
        "provenance": "Synthetic voltage fixture; not a physical recording",
        "max_gap_s": 1.0,
        "outside_trace": "error",
    }
    metadata.update(overrides)
    path.with_suffix(".csv.json").write_text(json.dumps(metadata))
    return path


def test_rejects_pack_voltage_even_when_numerically_in_curve_range(tmp_path, config):
    path = trace_file(tmp_path, voltage_reference="battery_pack_unverified")
    with pytest.raises(ValueError, match="ESC"):
        load_voltage_trace(path, config)


def test_rejects_changed_csv_and_missing_voltage_coverage(tmp_path, config):
    path = trace_file(tmp_path)
    path.write_text(path.read_text().replace("1,14", "1,15"))
    with pytest.raises(ValueError, match="SHA256"):
        load_voltage_trace(path, config)
    path = trace_file(tmp_path, max_gap_s=0.2)
    with pytest.raises(ValueError, match="gap"):
        load_voltage_trace(path, config)


def test_frozen_trace_moves_with_replay_start_and_does_not_extrapolate(
    tmp_path, config
):
    path = trace_file(tmp_path)
    config["voltage_trace"] = load_voltage_trace(path, config, time_offset_s=6.25)
    update_supply_voltage(config, 7.25)
    assert config["selected_voltage"] == 14
    np.testing.assert_allclose(config["force"], force_curve_at_voltage(config, 14))
    for time in (6.24, 8.26, float("nan")):
        with pytest.raises(ValueError):
            update_supply_voltage(config, time)


def test_explicit_hold_covers_warmup_but_is_identified(tmp_path, config):
    path = trace_file(tmp_path, outside_trace="hold")
    config["voltage_trace"] = load_voltage_trace(path, config, time_offset_s=6.25)
    update_supply_voltage(config, 0)
    assert config["selected_voltage"] == 16
    assert config["voltage_trace"]["outside_trace"] == "hold"
    update_supply_voltage(config, 20)
    assert config["selected_voltage"] == 12


def test_legacy_csv_retains_hold_without_claiming_verified_measurement(
    tmp_path, config
):
    path = tmp_path / "legacy.csv"
    path.write_text("sim_time,voltage_v\n0,16\n2,12\n")
    config["voltage_trace"] = load_voltage_trace(path, config)
    assert config["voltage_trace"]["voltage_reference"] == "unverified_legacy_csv"
    update_supply_voltage(config, 5)
    assert config["selected_voltage"] == 12


def test_runtime_selector_passes_replay_offset(tmp_path):
    path = trace_file(tmp_path, outside_trace="hold")
    args = argparse.Namespace(
        disable_thruster_perf=False,
        thruster_perf_direct=True,
        thruster_voltage_trace=str(path),
        thruster_voltage_time_offset_s=6.25,
    )
    config = select_thruster_performance_config(
        args=args,
        active_thruster_voltage=16,
        path=ROOT / "config/thruster_performance.json",
        plant_replay_direct_rcout=False,
    )
    update_supply_voltage(config, 7.25)
    assert config["selected_voltage"] == 14


def test_actual_mujoco_actuator_uses_aligned_voltage_at_each_update(tmp_path, simulator):
    import mujoco

    runtime = simulator()
    config = runtime.thruster_actuator.perf_cfg
    config["voltage_trace"] = load_voltage_trace(
        trace_file(tmp_path), config, time_offset_s=6.25
    )
    actuator, model, data = runtime.thruster_actuator, runtime.model, runtime.data
    base, q, v = (
        int(runtime.state.base_id),
        int(runtime.state.world_qpos_adr),
        int(runtime.state.world_qvel_adr),
    )
    data.qpos[q + 2] = -1.5
    data.qpos[q + 3 : q + 7] = [1, 0, 0, 0]
    data.qvel[:] = 0
    mujoco.mj_forward(model, data)
    for name, command, direction in (("yaw_lf", 0.5, 1), ("yaw_rr", -0.5, 1)):
        actuator.target.update({n: 0 for n in actuator.all_thruster_names})
        actuator.target[name] = command
        for sim_time, voltage in ((6.25, 16), (7.25, 14), (8.25, 12)):
            data.time = sim_time
            actuator.update_forces(10, base_id=base)
            # Look up the native ESC pulse, then express thrust on the scene axis.
            payload = json.loads(
                (ROOT / "config/thruster_performance.json").read_text()
            )
            curve = next(c for c in payload["curves"] if c["voltage_v"] == voltage)
            expected = direction * np.interp(
                1500 + 400 * direction * command, curve["pwm_us"], curve["force_n"]
            )
            assert actuator.force_cmd[name] == pytest.approx(expected, abs=1e-8)
            mujoco.mj_forward(model, data)
            np.testing.assert_allclose(
                data.qfrc_actuator[v : v + 3], actuator.last_force_body, atol=1e-6
            )


def test_voltage_time_interpolation_remains_the_default(tmp_path, config):
    path = trace_file(tmp_path, hold_max_age_s=0.01, sample_times=[-1])
    config["voltage_trace"] = load_voltage_trace(path, config)
    update_supply_voltage(config, 0.25)
    assert config["selected_voltage"] == 15.5


def test_past_only_voltage_never_uses_a_later_receipt(tmp_path, config):
    results = []
    for future in (12, 18):
        path = trace_file(
            tmp_path,
            f"sim_time,voltage_v\n0,16\n1,{future}\n2,14\n",
            outside_trace="hold", hold_max_age_s=0.01, sample_times=[-1],
        )
        config["voltage_trace"] = load_voltage_trace(
            path, config, time_offset_s=-0.75, hold_max_age_s=1.0
        )
        update_supply_voltage(config, np.nextafter(0.25, 0.0))
        results.append(config["selected_voltage"])
        update_supply_voltage(config, 0.25)
        assert config["selected_voltage"] == future
    assert results == [16, 16]


def test_last_sample_has_bounded_validity_even_with_endpoint_hold(tmp_path, config):
    path = trace_file(tmp_path, outside_trace="hold")
    config["voltage_trace"] = load_voltage_trace(
        path, config, time_offset_s=0.25, hold_max_age_s=0.125
    )
    update_supply_voltage(config, 1.375)
    assert config["selected_voltage"] == 14
    for t in (0.0, 0.5, np.nextafter(1.375, 2.0), 2.5, float("nan")):
        with pytest.raises(ValueError):
            update_supply_voltage(config, t)
        assert config["selected_voltage"] == 14
    update_supply_voltage(config, 2.375)
    assert config["selected_voltage"] == 12


def test_past_only_respects_strict_coverage_and_real_age_at_release(tmp_path, config):
    path = trace_file(tmp_path)
    config["voltage_trace"] = load_voltage_trace(
        path, config, time_offset_s=-0.0625, hold_max_age_s=0.125
    )
    update_supply_voltage(config, 0.0)
    assert config["selected_voltage"] == 16
    with pytest.raises(ValueError, match="stale"):
        update_supply_voltage(config, 0.1)
    with pytest.raises(ValueError, match="outside"):
        update_supply_voltage(config, 2.0)


@pytest.mark.parametrize("age", [0.0, -0.1, float("nan"), float("inf"), True])
def test_invalid_past_only_age_is_rejected(tmp_path, config, age):
    with pytest.raises(ValueError, match="age"):
        load_voltage_trace(trace_file(tmp_path), config, hold_max_age_s=age)


def test_past_only_rejects_unrepresentable_receipt_clock(tmp_path, config):
    with pytest.raises(ValueError, match="clock"):
        load_voltage_trace(
            trace_file(tmp_path), config, time_offset_s=-1e20, hold_max_age_s=0.2
        )


def test_cli_passes_voltage_sample_age_and_requires_recording(tmp_path):
    from sim.runtime.cli_profile import add_profile_args

    parser = argparse.ArgumentParser()
    add_profile_args(
        parser, scenes_dir=tmp_path, profile_path=tmp_path, thruster_perf_path=tmp_path
    )
    args = parser.parse_args(["--thruster-voltage-hold-max-age-s", "0.25"])

    def create():
        return select_thruster_performance_config(
            args=args, active_thruster_voltage=16,
            path=ROOT / "config/thruster_performance.json",
            plant_replay_direct_rcout=False, response_model="rpm",
        )

    with pytest.raises(ValueError, match="requires"):
        create()
    args.thruster_voltage_trace = str(trace_file(tmp_path))
    args.thruster_voltage_time_offset_s = -0.125
    config = create()
    assert config["selected_voltage"] == 16
    with pytest.raises(ValueError, match="stale"):
        update_supply_voltage(config, 0.25)
    args.thruster_voltage_time_offset_s = 0.5
    with pytest.raises(ValueError, match="before|outside"):
        create()


def test_legacy_hold_is_past_only_without_upgrading_provenance(tmp_path, config):
    path = tmp_path / "bus.csv"
    path.write_text("sim_time,voltage_v\n0,15.5\n1,13.5\n")
    trace = load_voltage_trace(path, config, hold_max_age_s=0.25)
    config["voltage_trace"] = trace
    update_supply_voltage(config, 0.2)
    assert trace["voltage_reference"] == "unverified_legacy_csv"
    assert config["selected_voltage"] == 15.5
    np.testing.assert_allclose(config["force"], force_curve_at_voltage(config, 15.5))
    with pytest.raises(ValueError, match="stale"):
        update_supply_voltage(config, 0.75)


def test_past_only_rejects_stale_voltage_before_mutating_motor(tmp_path, simulator):
    runtime = simulator()
    motor = runtime.thruster_actuator
    base = int(runtime.state.base_id)
    motor.perf_cfg["voltage_trace"] = load_voltage_trace(
        trace_file(tmp_path), motor.perf_cfg, hold_max_age_s=0.25
    )
    motor.target["yaw_lf"] = 0.5
    runtime.data.time = 1.125
    motor.update_forces(0.0125, base_id=base)
    assert motor.perf_cfg["selected_voltage"] == 14
    before = (dict(motor.state), dict(motor.force_cmd))
    runtime.data.time = 1.5
    with pytest.raises(ValueError, match="stale"):
        motor.update_forces(0.0125, base_id=base)
    assert (motor.state, motor.force_cmd) == before


def test_decimal_age_limit_includes_expiry_and_rejects_next_tick(tmp_path, config):
    path = trace_file(tmp_path, "sim_time,voltage_v\n0,16\n0.4,14\n1,12\n")
    config["voltage_trace"] = load_voltage_trace(path, config, hold_max_age_s=0.15)
    expiry = 0.4 + 0.15
    update_supply_voltage(config, expiry)
    assert config["selected_voltage"] == 14
    with pytest.raises(ValueError, match="stale"):
        update_supply_voltage(config, np.nextafter(expiry, np.inf))
