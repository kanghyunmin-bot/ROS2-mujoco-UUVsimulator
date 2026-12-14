"""Frozen-training feature ablations; accuracy-only by default, costs opt-in."""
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


def load_extra_profile(path):
    """Load a frozen, fully expanded external prior without fitting its coefficients."""
    from physics.sim_profile_validation import validate_sim_profile
    payload = json.loads(path.read_text())
    if not isinstance(payload, dict) or set(payload) != {"offline_candidate"}:
        raise ValueError("Extra profile must map exactly offline_candidate to an expanded profile")
    profile = payload["offline_candidate"]
    if not isinstance(profile, dict) or not profile or "extends" in profile:
        raise ValueError("Extra profile must be a nonempty expanded object without extends")
    validate_sim_profile(profile, profile_name="extra_registered_prior")
    return profile


def replay_candidate_window(streams, start, folder, profile, name, measure_cost=False):
    """Apply the same profile and motor override in both measurement modes."""
    import physics.t200 as t200
    original = cal.replay.create_runtime

    def create(runtime_args):
        runtime_args.profile_file = str(profile.resolve())
        return original(runtime_args)

    with ExitStack() as stack:
        stack.enter_context(patch.object(cal.replay, "create_runtime", create))
        if name == "instant_motor":
            stack.enter_context(patch.object(t200, "thruster_response", instant_response))
        if measure_cost:
            return cal.run_window(streams, start, folder, profile, "newton-mujoco")
        row = cal.replay._replay(streams, start, folder, "offline_candidate", "newton-mujoco")
    pressure = np.loadtxt(folder / "pressure.csv", delimiter=",", skiprows=1, ndmin=2)
    rates = np.loadtxt(folder / "rates.csv", delimiter=",", skiprows=1, ndmin=2)
    row["horizons"] = cal.horizon_metrics(pressure, rates)
    return row


def write_summary(result, path):
    """Use pooled measured results only; never synthesize unmeasured cost fields."""
    measured = result["timing_measured"]
    lines = ["# Frozen training feature ablation", "",
             "Accuracy uses identical starts and saved run2 profiles; no regression data select these candidates."]
    if measured:
        lines += ["Costs cover run_step only after excluding the first 100 physics steps per window.",
                  "Sensor publication and startup are excluded. These costs do not prove full-loop real-time compliance."]
    else:
        lines += ["No timing was collected in this accuracy-only run."]
    lines += ["", "| Candidate | Objective | Depth RMSE 1/3/5/10 s (m) | Rates 10 s x/y/z (rad/s) | Contacts |" +
              (" P50/P99 step (ms) | Over fixed 0.5 ms |" if measured else ""),
              "| --- | ---: | --- | --- | ---: |" + (" --- | ---: |" if measured else "")]
    for name, score in result["pooled"].items():
        depths = [score["horizons"][str(h)]["relative_depth_m"]["rmse"][0] for h in (1, 3, 5, 10)]
        fields = [name, f'{score["objective"]:.6f}',
                  "/".join(f"{v:.6f}" for v in depths),
                  "/".join(f"{v:.6f}" for v in score["horizons"]["10"]["rates_rad_s"]["rmse"]),
                  str(score["contact_steps"])]
        if measured:
            cost = score["cost"]
            fields += [f'{cost["p50_ms"]:.4f}/{cost["p99_ms"]:.4f}',
                       f'{100 * cost["over_budget_fraction"]:.3f}%']
        lines.append("| " + " | ".join(fields) + " |")
    lines += ["", "The inflow model uses an uncalibrated existing prior. The earlier DFKI fit is not a newly identified profile.",
              "The external prior, if supplied, is copied unchanged and hashed; this tool does not validate its physical provenance.",
              "Added mass stays zero where the supplied profiles set it to zero. Fully submerged geometry checks do not validate surface crossing.", ""]
    path.write_text("\n".join(lines))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("frozen_run", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--measure-cost", action="store_true",
                        help="Opt-in run_step timing after 100-step exclusion; default collects no costs")
    parser.add_argument("--extra-profile", type=Path,
                        help="Expanded JSON mapping under offline_candidate; no fitting is performed")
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
    candidates = build_candidates(standard, fit, sealed)
    if args.extra_profile is not None:
        candidates["extra_registered_prior"] = load_extra_profile(args.extra_profile)
    args.output.mkdir(parents=True, exist_ok=False)
    os.environ.update(ROS2_UUV_BAR30_WATER_DENSITY=str(cal.replay.RHO),
        ROS2_UUV_BAR30_GRAVITY=str(cal.replay.G),
        ROS2_UUV_BAR30_SURFACE_PRESSURE_PA=str(cal.replay.SURFACE_PA),
        UUV_RUN_MODE="plant_replay", ROS2_UUV_ALLOW_RCOUT_PLANT_OVERRIDE="1",
        ROS2_UUV_SITL_ALLOW_DIRECT_CMD="0", UUV_STARTUP_ALIGNMENT_HOLD="0",
        UUV_MJ_THRUSTER_DEBUG_CSV="", UUV_REAL_START_SEED_THRUSTER_STATE="0")
    result = {"complete": False, "timing_measured": args.measure_cost,
              "cost_scope": "run_step; first 100 steps excluded; no full-loop claim" if args.measure_cost else None,
              "extra_profile_sha256": cal.sha256(args.extra_profile) if args.extra_profile else None,
              "frozen_run_sha256": cal.sha256(args.frozen_run / "results.json"),
              "scene_sha256": cal.sha256(scene),
              "sealed_geoms_present": sealed, "windows": {}, "pooled": {},
              "engine": "newton-mujoco", "regression_used": False,
              "note": "One-factor accuracy ablations; no coefficient identification or real-time cost claims"}
    with (args.output / "runtime.log").open("w") as log, redirect_stdout(log):
        for name, candidate in candidates.items():
            profile = args.output / (name + ".json")
            profile.write_text(json.dumps({"offline_candidate": candidate}, indent=2))
            result["windows"][name] = []

            for window in schedule:
                trial = window["trial"]
                bag = args.frozen_run / "bags" / trial
                source = json.loads((bag / "source.json").read_text())
                if source != frozen["training"]["sources"][trial]["source"]:
                    raise ValueError("Frozen source provenance changed")
                streams = cal.read_trial(bag)
                folder = args.output / name / trial
                row = replay_candidate_window(streams, window["start_s"], folder,
                                              profile, name, args.measure_cost)
                if row["timestep_s"] != window["timestep_s"]:
                    raise ValueError("Frozen replay timestep changed")
                row["trial"] = trial
                result["windows"][name].append(row)
            aggregate = cal.aggregate if args.measure_cost else pool_accuracy
            result["pooled"][name] = aggregate(result["windows"][name])
            (args.output / "results.json").write_text(json.dumps(result, indent=2, allow_nan=False))
            print(name + " complete", file=sys.stderr, flush=True)
    result["complete"] = True
    (args.output / "results.json").write_text(json.dumps(result, indent=2, allow_nan=False))
    write_summary(result, args.output / "summary.md")
    count = sum(len(w) for w in result["windows"].values())
    print(f"Completed {count} frozen training windows; timing_measured={args.measure_cost}")


if __name__ == "__main__":
    main()
