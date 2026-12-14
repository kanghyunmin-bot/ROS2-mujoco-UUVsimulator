"""Accuracy-only independent feature ablations on frozen run2 training windows."""
from contextlib import ExitStack, redirect_stdout
from copy import deepcopy
import argparse
import json
import os
from pathlib import Path
import sys
from unittest.mock import patch

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import calibrate_horizons as cal


def build_candidates(standard, calibrated, sealed_geoms):
    standard = deepcopy(standard)
    result = {"standard_6dof": standard, "instant_motor": deepcopy(standard),
              "inflow_prior": deepcopy(standard),
              "translation_damping_only": deepcopy(standard),
              "sealed_displacement": deepcopy(standard),
              "previous_dfki_fit": deepcopy(calibrated)}
    result["inflow_prior"]["thruster_inflow"] = {
        "active": True, "calibration_status": "uncalibrated_prior",
        "provenance": "Existing ThrusterInflowConfig defaults; not identified from DFKI"}
    for key in ("linear_damping_angular", "quadratic_damping_angular"):
        result["translation_damping_only"][key] = [0., 0., 0.]
    result["sealed_displacement"]["displacement_geoms"] = list(sealed_geoms)
    return result


def instant_response(current, target, dt, tau_up, tau_down):
    """Remove only rotor lag; keep measured steady thrust, deadband and voltage."""
    return target


def pool_accuracy(windows):
    result = {}
    objectives = []
    for h in ("1", "3", "5", "10"):
        result[h] = {}
        for metric in ("relative_depth_m", "pressure_pa", "rates_rad_s"):
            rows = [w["horizons"][h][metric] for w in windows]
            count = sum(r["n"] for r in rows)
            rmse = np.sqrt(sum(r["n"] * np.square(r["rmse"]) for r in rows) / count)
            result[h][metric] = {"n": count, "rmse": rmse.tolist()}
        depth = np.asarray(result[h]["relative_depth_m"]["rmse"]) / .5
        rates = np.asarray(result[h]["rates_rad_s"]["rmse"]) / .2
        objectives.append(float((np.mean(depth**2) + np.mean(rates**2)) / 2))
    return {"horizons": result, "objective": float(np.mean(objectives)),
            "contact_steps": sum(w["contact_steps"] for w in windows)}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("frozen_run", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    frozen = json.loads((args.frozen_run / "results.json").read_text())
    standard = json.loads((args.frozen_run / "standard.json").read_text())["offline_candidate"]
    fit = json.loads((args.frozen_run / "previous_dfki_fit.json").read_text())["offline_candidate"]
    live = json.loads(cal.CONFIG.read_text())
    sealed = live["bluerov2_displacement"]["displacement_geoms"]
    import mujoco
    scene = cal.RUNTIME / "scenes/bluerov2_dfki_scene.xml"
    model = mujoco.MjModel.from_xml_path(str(scene))
    if any(mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, n) < 0 for n in sealed):
        raise ValueError("Sealed displacement proxy missing from DFKI scene")
    schedule = frozen["training"]["windows"]["standard"]
    cal.validate_split([w["trial"] for w in schedule], "training")
    args.output.mkdir(parents=True, exist_ok=False)
    os.environ.update(ROS2_UUV_BAR30_WATER_DENSITY=str(cal.replay.RHO),
        ROS2_UUV_BAR30_GRAVITY=str(cal.replay.G),
        ROS2_UUV_BAR30_SURFACE_PRESSURE_PA=str(cal.replay.SURFACE_PA),
        UUV_RUN_MODE="plant_replay", ROS2_UUV_ALLOW_RCOUT_PLANT_OVERRIDE="1",
        ROS2_UUV_SITL_ALLOW_DIRECT_CMD="0", UUV_STARTUP_ALIGNMENT_HOLD="0",
        UUV_MJ_THRUSTER_DEBUG_CSV="", UUV_REAL_START_SEED_THRUSTER_STATE="0")
    candidates = build_candidates(standard, fit, sealed)
    result = {"complete": False, "timing_measured": False,
              "frozen_run_sha256": cal.sha256(args.frozen_run / "results.json"),
              "scene_sha256": cal.sha256(scene),
              "sealed_geoms_present": sealed, "windows": {}, "pooled": {},
              "engine": "newton-mujoco", "regression_used": False,
              "note": "One-factor accuracy ablations; no coefficient identification or real-time cost claims"}
    original = cal.replay.create_runtime
    with (args.output / "runtime.log").open("w") as log, redirect_stdout(log):
        import physics.t200 as t200
        for name, candidate in candidates.items():
            profile = args.output / (name + ".json")
            profile.write_text(json.dumps({"offline_candidate": candidate}, indent=2))
            result["windows"][name] = []

            def create(runtime_args):
                runtime_args.profile_file = str(profile.resolve())
                return original(runtime_args)

            with ExitStack() as stack:
                stack.enter_context(patch.object(cal.replay, "create_runtime", create))
                if name == "instant_motor":
                    stack.enter_context(patch.object(t200, "thruster_response", instant_response))
                for window in schedule:
                    trial = window["trial"]
                    bag = args.frozen_run / "bags" / trial
                    source = json.loads((bag / "source.json").read_text())
                    if source != frozen["training"]["sources"][trial]["source"]:
                        raise ValueError("Frozen source provenance changed")
                    streams = cal.read_trial(bag)
                    folder = args.output / name / trial
                    row = cal.replay._replay(streams, window["start_s"], folder,
                                              "offline_candidate", "newton-mujoco")
                    if row["timestep_s"] != window["timestep_s"]:
                        raise ValueError("Frozen replay timestep changed")
                    pressure = np.loadtxt(folder / "pressure.csv", delimiter=",", skiprows=1, ndmin=2)
                    rates = np.loadtxt(folder / "rates.csv", delimiter=",", skiprows=1, ndmin=2)
                    row.update(trial=trial, horizons=cal.horizon_metrics(pressure, rates))
                    result["windows"][name].append(row)
            result["pooled"][name] = pool_accuracy(result["windows"][name])
            (args.output / "results.json").write_text(json.dumps(result, indent=2, allow_nan=False))
            print(name + " complete", file=sys.stderr, flush=True)
    result["complete"] = True
    (args.output / "results.json").write_text(json.dumps(result, indent=2, allow_nan=False))
    print("Completed 30 frozen training windows; no costs measured")


if __name__ == "__main__":
    main()
