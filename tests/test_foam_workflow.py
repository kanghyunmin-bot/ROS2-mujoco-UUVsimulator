"""Regression checks for frozen-geometry CFD preparation and acceptance gates."""
import importlib.util
import json
from pathlib import Path
from unittest.mock import patch
import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[1]


def load(name):
    spec = importlib.util.spec_from_file_location(name, ROOT/"tools"/f"{name}.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


foam = load("foam_hull")
fit = load("fit_foam")


def test_reverse_boundary_and_turbulence(tmp_path):
    grid = [np.arange(3.)]*3
    fluid = np.ones((2, 2, 2), dtype=bool)
    foam._poly(tmp_path, grid, fluid, 0, -1)
    foam._case(tmp_path, 0, -.5, 150)
    assert "uniform (-0.5 -0.0 -0.0)" in (tmp_path/"0/U").read_text()
    assert "nan" not in (tmp_path/"0/epsilon").read_text()
    boundary = (tmp_path/"constant/polyMesh/boundary").read_text()
    assert "inlet\n{ type patch; nFaces 4;" in boundary
    assert "outlet\n{ type patch; nFaces 4;" in boundary


def case(path, speed=-.5):
    path.mkdir()
    (path/"input.json").write_text(json.dumps(dict(axis=0, speed=speed, steps=150,
       cells=8, h_m=.03, geometry_sha256="same", refinement=1, reference_pitch_m=.03)))
    force = path/"postProcessing/drag/0/force.dat"
    force.parent.mkdir(parents=True)
    np.savetxt(force, np.column_stack([np.arange(1,151), np.full(150,-10.), np.zeros((150,2))]))
    (path/"run.log").write_text("Solving for Ux, Initial residual = 0.0001, Final residual = 1e-9\ntime step continuity errors : sum local = 1e-8, global = 0\nEnd")
    (path/"check.log").write_text("Mesh OK.\n")


def test_reverse_force_quality(tmp_path):
    p = tmp_path/"case"
    case(p)
    assert fit._case(p, 0, -.5)["mean_N"] == 10
    (p/"check.log").write_text("Failed 1 mesh checks.")
    with pytest.raises(ValueError, match="Mesh quality"):
        fit._case(p, 0, -.5)


def test_grid_geometry_guard():
    rows = [dict(geometry_sha256="same", h_m=h, mean_N=f) for h,f in [(3,10),(2,11),(1,12)]]
    with patch.object(fit, "_case", side_effect=rows):
        result = fit.grid_study([Path("a"),Path("b"),Path("c")])
    assert result["monotone"]
    assert result["accepted"] is False
    rows[-1]["geometry_sha256"] = "changed"
    with patch.object(fit, "_case", side_effect=rows), pytest.raises(ValueError, match="hashes"):
        fit.grid_study([Path("a"),Path("b"),Path("c")])


def test_grid_requires_three():
    with pytest.raises(ValueError, match="three"):
        fit.grid_study([Path("a"), Path("b")])


def test_parallel_completion_and_missing_mesh_report(tmp_path):
    path = tmp_path / "parallel"
    case(path)
    with (path/"run.log").open("a") as stream:
        stream.write("\nFinalising parallel run\n")
    assert fit._case(path, 0, -.5)["mean_N"] == 10.
    (path/"check.log").unlink()
    with pytest.raises(ValueError, match="Missing checkMesh"):
        fit._case(path, 0, -.5)


def test_signed_screen_uses_opposite_relative_velocity(tmp_path):
    from tools.foam_screen import signed_screen

    def read(path, axis, flow):
        magnitude = abs(flow)
        factor = (20 if flow > 0 else 10) + axis
        return dict(geometry_sha256="frozen", h_m=.01, cells=250, pressure="PCG",
                    mean_N=factor*magnitude*magnitude + (3. if magnitude == .5 else 0.))

    with patch("tools.foam_screen._case", side_effect=read):
        result = signed_screen(tmp_path)
    fields = result["replacement"]
    np.testing.assert_allclose(fields["quadratic_damping_linear"], [10, 11, 12])
    np.testing.assert_allclose(fields["negative_velocity_quadratic_damping"], [20, 21, 22])
    assert result["by_vehicle_relative_velocity"]["positive"]["sway"]["reserved_error_N"] == pytest.approx(-3.)
    assert result["accepted"] is False


def test_integer_refinement_retains_all_wall_locations():
    xyz, fluid, base = foam._mesh(.03, 1, near_hull=True)
    fine, refined, meta = foam._mesh(.03, 3, near_hull=True)
    assert meta["geometry_sha256"] == base["geometry_sha256"]
    assert meta["solid_volume_m3"] == base["solid_volume_m3"]
    assert meta["cells"] > base["cells"]
    for axis, (coarse, split) in enumerate(zip(xyz, fine)):
        assert set(coarse).issubset(set(split))
        splits = np.diff(np.searchsorted(split, coarse))
        fluid = np.repeat(fluid, splits, axis=axis)
    np.testing.assert_array_equal(refined, fluid)
