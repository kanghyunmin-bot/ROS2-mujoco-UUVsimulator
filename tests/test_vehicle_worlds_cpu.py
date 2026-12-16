"""Checks for independent CPU command replay and endpoint comparison."""
import csv
import json

import numpy as np
import pytest

from tools.vehicle_worlds_cpu import compare_worlds, seeded_inputs, world_currents


def test_seeded_schedule_repeatability_and_world_independence():
    seeds, commands = seeded_inputs(3, 41, 731)
    seeds2, commands2 = seeded_inputs(3, 41, 731)
    np.testing.assert_array_equal(seeds, seeds2)
    np.testing.assert_array_equal(commands, commands2)
    assert commands.shape == (3, 3, 6)
    assert np.max(np.abs(commands)) <= .35
    assert not np.array_equal(commands[:, 0], commands[:, 1])
    np.testing.assert_array_equal(world_currents(3, 731, .2), world_currents(3, 731, .2))


def row():
    return dict(position=np.zeros(3), quaternion=np.array([0., 0., 0., 1.]), velocity=np.zeros(3),
                angular_velocity=np.zeros(3), rpm=np.zeros(6), force=np.zeros(6), target=np.zeros(6),
                current=np.zeros(3), voltage=14.8, contact_count=0, ticks=20, seed=123)


def gpu_fixture(path):
    (path / "result.json").write_text(json.dumps({"worlds": 1, "steps": 20, "seed": 731, "reset_world": None}))
    gpu = dict(world=0, seed=123, ticks=20, x_m=0, y_m=0, z_m=0, vx_mps=0, vy_mps=0, vz_mps=0,
               current_x_mps=0, current_y_mps=0, current_z_mps=0, voltage_v=14.8)
    for key in ("rpm", "force", "target"):
        for i in range(6):
            gpu[f"{key}_{i}_n" if key == "force" else f"{key}_{i}"] = 0
    with (path / "worlds.csv").open("w", newline="") as file:
        writer = csv.DictWriter(file, fieldnames=list(gpu))
        writer.writeheader()
        writer.writerow(gpu)
    return gpu


def test_endpoint_comparison_marks_missing_orientation(tmp_path):
    gpu_fixture(tmp_path)
    result = compare_worlds([row()], tmp_path, {"worlds": 1, "steps": 20, "seed": 731})[0]
    assert result["position_error_m"] == 0 and result["velocity_error_mps"] == 0
    assert result["rpm_within_tolerance"] and result["force_within_tolerance"]
    assert result["attitude_geodesic_error_rad"] is None
    assert result["angular_velocity_error_rad_s"] is None


def test_endpoint_comparison_rejects_unmatched_inputs_and_resets(tmp_path):
    gpu_fixture(tmp_path)
    changed = row()
    changed["target"][0] = .1
    with pytest.raises(ValueError, match="input or water current"):
        compare_worlds([changed], tmp_path, {"worlds": 1})
    path = tmp_path / "result.json"
    metadata = json.loads(path.read_text())
    metadata["reset_world"] = 1
    path.write_text(json.dumps(metadata))
    with pytest.raises(ValueError, match="world reset"):
        compare_worlds([row()], tmp_path, {"worlds": 1})


def test_small_native_cpu_run_preserves_seed_and_command(tmp_path):
    from tools.vehicle_worlds_cpu import run
    output = tmp_path / "cpu"
    result = run(output, worlds=1, steps=25, seed=731, current_spread=0.)
    assert result["worlds"] == 1 and result["steps"] == 25
    seeds, commands = seeded_inputs(1, 25, 731)
    with (output / "worlds.csv").open(newline="") as file:
        saved = next(csv.DictReader(file))
    assert int(saved["seed"]) == seeds[0] and int(saved["ticks"]) == 25
    np.testing.assert_allclose([float(saved[f"target_{i}"]) for i in range(6)], commands[-1, 0], atol=1.e-8)


@pytest.mark.parametrize("sign", [1., -1.])
def test_endpoint_resolves_small_rotations_with_float32_roundoff(tmp_path, sign):
    # Roundoff in the norm would swamp the true 0.00002 rad rotation under acos(dot).
    record = gpu_fixture(tmp_path)
    record.update(qx=sign*1.e-5, qy=0, qz=0, qw=sign*.99999996, wx_rad_s=0, wy_rad_s=.01, wz_rad_s=0)
    with (tmp_path / "worlds.csv").open("w", newline="") as file:
        writer = csv.DictWriter(file, fieldnames=list(record))
        writer.writeheader()
        writer.writerow(record)
    result = compare_worlds([row()], tmp_path, {"worlds": 1})[0]
    assert result["attitude_geodesic_error_rad"] == pytest.approx(2.e-5, abs=1e-11)
    assert result["angular_velocity_error_rad_s"] == pytest.approx(.01)


def test_reject_partial_endpoint_state(tmp_path):
    record = gpu_fixture(tmp_path)
    record["qx"] = 0.
    with (tmp_path / "worlds.csv").open("w", newline="") as file:
        writer = csv.DictWriter(file, fieldnames=list(record))
        writer.writeheader()
        writer.writerow(record)
    with pytest.raises(ValueError, match="Incomplete GPU"):
        compare_worlds([row()], tmp_path, {"worlds": 1})


def test_cad_world_records_full_input_identity(tmp_path):
    from tools.vehicle_worlds_cpu import run

    report = run(tmp_path / "cad", 1, 40, 731, 0., profile="bluerov2_cad")
    assert report["profile"] == "bluerov2_cad"
    assert len(report["command_sha256"]) == 64
    assert report["contact_points"] == [0]
    assert report["wall_with_endpoints_s"] >= report["summed_world_simulation_wall_s"]
