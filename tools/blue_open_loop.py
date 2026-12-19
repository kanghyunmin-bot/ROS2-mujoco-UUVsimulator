"""Audit matched Standard-six open-loop regression without running a simulator.

The caller supplies the original results-manifest digest from a separate
record. Only declared archive data are read. No code in the archive is run.
"""
from __future__ import annotations

import argparse
import hashlib
import json
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
from scipy.spatial.transform import Rotation

MODELS = ("cad", "sf", "panel", "sf0")
PAIRS = {
    "primary": ("cad_both", "sf_both"), "stock": ("cad_stock", "sf_stock"),
    "cad_change": ("cad_both", "cad_stock"), "sf_change": ("sf_both", "sf_stock"),
    "surface": ("panel_both", "cad_both"), "added": ("sf0_both", "sf_both"),
    "mass": ("cad_both", "sf0_both"), "patch": ("panel_both", "sf_both"),
}
STARTS = {f"r{i}" for i in (0, 40, 70, 100, 130, 160, 190, 220, 250, 280, 310, 340)}
TRAIN = {"t1": "random", "t2": "circle", "t7": "random",
         "t8": "circle", "t12": "circle", "t14": "random"}
PLANT = Path(__file__).resolve().parents[1] / "uuv_mujoco"
CONFIG = PLANT / "config/sim_profiles_bluerov2.json"
MASS_KG = 10.012
DENSITY = 1007.3812179939846
# Effective mass of the registered Stonefish 42-part compound in this fluid.
SF42_EFFECTIVE_KG = 49.10476562744548


def require(condition, message):
    if not condition:
        raise ValueError(message)


def unique_fields(items):
    obj = dict(items)
    require(len(obj) == len(items), "Duplicate JSON field")
    return obj


def invalid_number(value):
    raise ValueError(f"Invalid JSON number: {value}")


class Archive:
    """Resolve only expected paths and follow the local hash chain."""

    def __init__(self, root, digest):
        self.root = Path(root).resolve(strict=True)
        self.hashes = {"results.sha256": digest}
        for kind in ("results", "eval", "allocation", "regression", "parity", "freeze", "train", "inputs"):
            for line in self.checked(kind + ".sha256").read_text().splitlines():
                sha, name = line.split("  ", 1)
                require(self.hashes.setdefault(name, sha) == sha, "Conflicting archive digests")

    def checked(self, name):
        path = self.root / name
        require(path.resolve(strict=True) == path and path.is_relative_to(self.root)
                and path.is_file() and hashlib.sha256(path.read_bytes()).hexdigest() == self.hashes.get(name),
                f"Missing or changed evidence: {name}")
        return path

    def read(self, name):
        return json.loads(self.checked(name).read_text(), object_pairs_hook=unique_fields,
                          parse_constant=invalid_number)


def parameters(u):
    require(isinstance(u, (list, tuple, np.ndarray)) and np.shape(u) == (11,)
            and all(not isinstance(v, (bool, np.bool_)) and isinstance(v, (int, float, np.integer, np.floating))
                    for v in u), "Expected eleven numeric parameters")
    x = np.asarray(u, float)
    require(x.shape == (11,) and np.isfinite(x).all()
            and (x >= [-2.] + [0.] * 6 + [-1.] * 4).all() and (x <= 1.).all(),
            "Invalid normalized parameters")
    return np.r_[2**x[0], x[1:7] * [40, 60, 80, 3, 4, 6], 1. + .025*x[7],
                 .008*x[8], .008*x[9], .020 + .015*x[10]]


def cad_profile(u):
    """Reconstruct the opt-in matched CAD profile from its parent and fit."""
    a = parameters(u)
    profiles = json.loads(CONFIG.read_text())
    profile = {**profiles["bluerov2_standard"], **profiles["bluerov2_cad"]}
    require(profile.pop("extends") == "bluerov2_standard"
            and profile["displacement_source"] == "bluerov2_cad", "Unexpected CAD parent")
    profile.update(buoyancy_scale=a[7], cob_x_offset=a[8], cob_y_offset=a[9], cob_z_offset=a[10])
    for order in ("linear", "quadratic"):
        for suffix, residual in (("linear", a[1:4]), ("angular", a[4:7])):
            key = f"{order}_damping_{suffix}"
            values = np.asarray(profile[key]) * a[0]
            if order == "linear":
                values += residual
            profile[key] = values.tolist()
    return {"transfer": profile}


def validate_split(train, cases, excluded):
    require(set(cases) | set(excluded) == STARTS and not set(cases).intersection(excluded)
            and cases, "Unexpected or missing regression releases")
    sources = {}
    for key, trial in TRAIN.items():
        row = train[key]
        require(row["trial"] == trial and row["n"] == 30
                and sources.setdefault(trial, row["bag"]) == row["bag"], "Training split changed")
    records = {row["bag"] for row in cases.values()}
    require(len(records) == 1 and len(set(sources.values()) | records) == 3, "Recording overlap")
    for key, row in cases.items():
        require(row["trial"] == "serpentine" and row["n"] == 300 and int(key[1:]) == row["offset"],
                "Unexpected regression split")


def validate_fit(fit, engine, u):
    """Check the stored joint fit without training or evaluating a new proposal."""
    history, best = fit["history"], fit["best"]
    require(fit["keys"] == list(TRAIN) and fit["arm"] == engine and fit["group"] == "both"
            and len(history) == 27 and type(best) is int and 0 <= best < 27, "Fit header changed")
    for i, row in enumerate(history):
        parameters(row["u"])
        require(type(row["id"]) is int and row["id"] == i
                and type(row["loss"]) in (float, int) and 0 <= row["loss"] <= 1.e6
                and len(row["complete"]) == len(TRAIN)
                and all(type(status) is bool for status in row["complete"])
                and (all(row["complete"]) == (row["loss"] < 1.e6)), "Bad proposal record")
    require(not any(history[0]["u"]) and all(history[best]["complete"])
            and fit["score"] == history[best]["loss"] == min(row["loss"] for row in history)
            and fit["u"] == u == history[best]["u"]
            and np.allclose(fit["a"], parameters(u), atol=1.e-12, rtol=0.), "Fit changed")


def check_event(event, ticks, samples, requested):
    require(type(ticks) is int and type(samples) is int and type(requested) is int
            and 1 < ticks <= requested * 200, "Invalid tick or sample count")
    if event == "complete":
        require(ticks == requested * 200 and samples == requested, "Incomplete replay")
    else:
        require(event in ("contact", "bounds") and samples == (ticks - 1) // 200,
                "Unmatched stop event")


def outside(state):
    x, y, z = state[:3]
    return abs(x) >= 9.5 or abs(y) >= 11.5 or not -7.5 < z < -.5


def check_stop(event, stop):
    if event == "complete":
        require(stop.size == 0, "Unexpected stop state")
    else:
        require(stop.shape == (13,) and np.isfinite(stop).all()
                and (event == "contact" or outside(stop)), "Invalid stop state")


def cad_states(path, note, motor):
    ticks, n = note["ticks"], note["n"]
    with np.load(path) as data:
        counts = data["cost"]
        contacts = data["ncon"].item()
        loads = data["loads"]
        require(str(data["event"]) == note["event"] and data["ticks"].item() == ticks
                and counts.shape == (ticks,) and (counts > 0).all() and np.isfinite(counts).all()
                and np.array_equal(data["controls"], motor[:(ticks+24)//25])
                and type(contacts) is int and contacts >= 0
                and (contacts > 0) == (note["event"] == "contact"), "Invalid CAD trace")
        check_stop(note["event"], data["stop"])
        require(loads.shape == (n+1, 11) and np.isfinite(loads).all()
                and np.allclose(loads[:, 0], np.r_[.0005, np.arange(1, n+1)/10],
                                rtol=0., atol=1.e-8), "Invalid CAD clock")
        return data["z"]


def stonefish_states(path, note):
    lines = path.read_text().splitlines()
    require(len(lines) >= 4 and lines[0].startswith("# physical ") and lines[-1].startswith("# audit "),
            "Missing Stonefish metadata")
    physical = np.array(lines[0].split()[2:], float)
    audit = np.array(lines[-1].split()[2:], float)
    a = note["a"]
    effective = {"sf": SF42_EFFECTIVE_KG, "sf0": MASS_KG}[note["engine"]]
    expected = [MASS_KG, effective, MASS_KG / DENSITY * a[7], *a[8:11], .099, .178, .269]
    require(physical.shape == (9,) and np.allclose(physical, expected, rtol=0., atol=2.e-10),
            "Inconsistent Stonefish mass, inertia or trim")
    require(audit.shape == (10,) and np.isfinite(audit).all() and audit[0] == note["ticks"]
            and audit[1] > .5 and 0. <= audit[2] < 1.e-5 and audit[6] > 0.,
            "Invalid Stonefish audit")
    stopped = lines[-2].startswith("# stop ")
    rows = np.loadtxt(lines[1:-2 if stopped else -1], ndmin=2, comments=None)
    require(note["event"] == ("bounds" if stopped else "complete")
            and rows.shape == (note["n"]+2, 32) and np.isfinite(rows).all()
            and np.allclose(rows[:, 0], np.r_[0., .0005, np.arange(1, len(rows)-1)/10],
                            rtol=0., atol=1.e-8), "Invalid Stonefish trace")
    if stopped:
        stop = np.array(lines[-2].split()[2:], float)
        require(stop.shape == (14,) and stop[0] == note["ticks"], "Incorrect stop tick")
        check_stop(note["event"], stop[1:])
    return rows[:, 1:14]


def vector_digest(u):
    return hashlib.sha256(np.asarray(u, dtype="<f8").tobytes()).hexdigest()


def trace_name(engine, key, u):
    return f"{engine}_{key}_{vector_digest(u)}"


def standard_basis():
    """Assemble site forces and geometric moments about the Standard COM."""
    body = ET.parse(PLANT / "scenes/bluerov2/vehicle_body.xml")
    motors = ET.parse(PLANT / "scenes/bluerov2_dfki_scene.xml").findall("actuator/motor")
    names = ["yaw_rf", "yaw_lf", "yaw_rr", "yaw_lr", "ver_rf", "ver_lf"]
    require([m.get("name") for m in motors] == names
            and [m.get("site") for m in motors] == ["thr_" + name for name in names],
            "Unexpected Standard motor order")
    com = np.array(body.find("inertial").attrib["pos"].split(), float)
    sites = np.array([body.find(f"site[@name='thr_{name}']").attrib["pos"].split() for name in names], float)
    gear = np.array([m.attrib["gear"].split() for m in motors], float)
    require(gear.shape == (6, 6) and not gear[:, 3:].any(), "Unexpected site torques")
    return np.c_[gear[:, :3], np.cross(sites - com, gear[:, :3])]


def check_drive(packet, drive):
    """Check the shared release and 80 Hz body-wrench stream consumed by Stonefish."""
    s, motor, forces = drive["s"], drive["rotor"], drive["F"]
    steps = np.full(2480, .0125)
    steps[80] = .0005
    require(s.shape == (12,) and np.isfinite(s).all() and not outside(s)
            and motor.shape == forces.shape == (2400, 6) and np.isfinite(forces).all()
            and np.isfinite(motor).all() and np.max(np.abs(motor)) <= 60.
            and np.array_equal(drive["dt"], steps), "Invalid six-channel input")
    require(np.allclose(motor @ standard_basis(), forces, atol=1.e-10, rtol=0.),
            "Motor forces and Stonefish wrenches disagree")
    pose = Rotation.from_euler("xyz", s[6:9])
    initial = np.r_[s[:3], pose.as_quat(), s[3:6], pose.apply(s[9:])]
    lines = packet.read_text().splitlines()
    require(len(lines) == 2402 and lines[0] == "2400 0"
            and np.array_equal(np.asarray(lines[1].split(), float), initial)
            and np.array_equal(np.loadtxt(lines[2:], comments=None), forces),
            "Unmatched Stonefish drive packet")
    return motor, initial


def load_trace(archive, engine, key, u, motor, saved):
    name = f"evaluation/{trace_name(engine, key, u)}/"
    note = archive.read(name + "done.json")
    source = f"regression/{key}"
    family = "sf" if engine == "sf0" else engine
    config = f"cfg/{family}-{vector_digest(u)}"
    archive.checked(config)
    require(note == saved and note["key"] == key and note["engine"] == engine and note["u"] == u
            and note["a"] == parameters(u).tolist()
            and note["cfg"] == archive.hashes[config]
            and note["input"] == archive.hashes[source + ".drive.npz"]
            and note["packet"] == archive.hashes[source + ".packet"]
            and note["code"] == archive.hashes["code.sha256"], "Unmatched release")
    check_event(note["event"], note["ticks"], note["n"], len(motor)//8)
    native = engine.startswith("sf")
    files = {"trace", "console.log"} if native else {"trace.npz"}
    require(note["files"] == {f: archive.hashes[name + f] for f in files}, "Wrong trace digest")
    if native:
        archive.checked(name + "console.log")
        states = stonefish_states(archive.checked(name + "trace"), note)
    else:
        states = cad_states(archive.checked(name + "trace.npz"), note, motor)
    require(states.shape == (note["n"]+2, 13) and np.isfinite(states).all()
            and not any(outside(row) for row in states)
            and np.allclose(np.linalg.norm(states[:, 3:7], axis=1), 1., rtol=0., atol=1.e-9),
            "Invalid state or rotation")
    return states


def validate_allocation(jobs, cases, frozen):
    expected = {(key, engine, mode) for key in cases for engine in MODELS for mode in ("stock", "both")}
    for row in jobs:
        key, engine, mode = row["key"], row["engine"], row["condition"]
        if key in {"b7", "b8", "b12", "b14"}:
            require(row["source"] == "inputs", "Unexpected development release")
            continue
        require(row["source"] == "regression" and (key, engine, mode) in expected,
                "Duplicate or unexpected regression release")
        expected.remove((key, engine, mode))
        u = frozen[engine]["both"] if mode == "both" else [0.]*11
        require(row["u"] == u and row["trace"] == trace_name(engine, key, u),
                "Wrong allocated parameters")
    require(not expected, "Missing regression release")


def errors(ref, states):
    """Skip the release and first 0.5 ms probe. Score the pressure site and COM separately."""
    require(ref.shape == (301, 7) and np.isfinite(ref[:, 2:]).all()
            and np.array_equal(np.isnan(ref[:, 0]), np.isnan(ref[:, 1]))
            and not np.isinf(ref).any() and np.isfinite(ref[0]).all(), "Invalid reference")
    pose = Rotation.from_quat(states[:, 3:7])
    observed = Rotation.from_euler("xyz", ref[:, 3:6])
    require(np.allclose(states[0, :3], ref[0, :3], rtol=0., atol=1.e-8)
            and (pose[0].inv() * observed[0]).magnitude() < 1.e-8, "Unmatched initial pose")
    n = len(states) - 2
    if n == 0:
        return np.empty((0, 4))
    sim, real = pose[2:], observed[1:n+1]
    delta = states[2:, :3] - ref[1:n+1, :3]
    lever = [-.15, .04, .0815]
    dz = delta[:, 2] + sim.apply(lever)[:, 2] - real.apply(lever)[:, 2]
    yaw = sim.as_euler("xyz")[:, 2] - ref[1:n+1, 5]
    return np.c_[np.degrees((real.inv()*sim).magnitude()), np.degrees(np.arctan2(np.sin(yaw), np.cos(yaw))),
                 np.linalg.norm(delta[:, :2], axis=1), -dz]


def paired(data, left, right, n, column):
    """Use complete, equally weighted starts and identical observation masks."""
    samples = []
    for key, models in data.items():
        a, b = (models[name][:n, column] for name in (left, right))
        if min(len(a), len(b)) < n:
            continue
        valid = np.isfinite(a)
        require(np.array_equal(valid, np.isfinite(b)), "Unequal observation masks")
        if valid.any():
            samples.append((key, np.mean(a[valid]**2), np.mean(b[valid]**2)))
    result = dict(starts=[s[0] for s in samples], paired=len(samples), eligible=len(data))
    if samples:
        result["rmse"] = np.sqrt(np.mean([s[1:] for s in samples], axis=0)).tolist()
        result["left_wins"] = sum(int(a < b) for _, a, b in samples)
    return result


def audit(archive):
    cases = archive.read("regression/cases.json")
    excluded = archive.read("regression/excluded.json")
    validate_split(archive.read("inputs/cases.json"), cases, excluded)
    origins = [row["t0"] - row["offset"] for row in cases.values()]
    require(np.isfinite(origins).all() and np.ptp(origins) < 1.e-9, "Regression clock changed")
    frozen = archive.read("frozen.json")
    for engine in MODELS:
        fit = archive.read(f"fit/{engine}_both.json")
        u = frozen[engine]["both"]
        validate_fit(fit, engine, u)
    validate_allocation(archive.read("allocation.json"), cases, frozen)
    receipts = archive.read("receipts.json")
    profile = cad_profile(frozen["cad"]["both"])
    require(profile == archive.read("cad139.json"), "CAD configuration differs from the frozen export")
    data = {}
    for key in cases:
        with np.load(archive.checked(f"regression/{key}.drive.npz")) as drive:
            motor, initial = check_drive(archive.checked(f"regression/{key}.packet"), drive)
        with np.load(archive.checked(f"regression/{key}.ref.npz")) as ref:
            obs = ref["obs"]
        data[key] = {}
        for engine in MODELS:
            for mode in ("both", "stock"):
                u = frozen[engine]["both"] if mode == "both" else [0.]*11
                saved = receipts[f"{key}_{engine}_{mode}"]
                states = load_trace(archive, engine, key, u, motor, saved)
                require(np.allclose(states[0, 7:], initial[7:], rtol=0., atol=1.e-9),
                        "Unmatched initial velocity")
                data[key][engine + "_" + mode] = errors(obs, states)
    previous = archive.read("matched.json")["serpentine"]
    report = {}
    for label, (left, right) in PAIRS.items():
        report[label] = {}
        for horizon in (1, 5, 10, 30):
            row = {}
            for column, metric in enumerate(("so3", "yaw", "xy", "depth")):
                baseline = previous[label][str(horizon)][metric]
                require(baseline["models"] == [left, right], "Comparison arms changed")
                value = paired(data, left, right, 10*horizon, column)
                require(len(baseline["starts"]) == len(set(baseline["starts"]))
                        and set(value["starts"]) == set(baseline["starts"])
                        and value["paired"] == baseline["paired"] and value["eligible"] == baseline["denominator"]
                        and value.get("left_wins") == baseline.get("wins")
                        and np.allclose(value.get("rmse", []), baseline.get("rmse", []),
                                        rtol=1.e-8, atol=1.e-7), "Reported scores disagree")
                row[metric] = dict(models=[left, right], **value)
            report[label][horizon] = row
    return dict(excluded=excluded, regression=report), profile


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("study", type=Path)
    parser.add_argument("--sha256", required=True, help="Trusted digest of results.sha256")
    parser.add_argument("--export-cad", type=Path, help="Write a new opt-in profile after verification")
    args = parser.parse_args()
    result, profile = audit(Archive(args.study, args.sha256))
    if args.export_cad:
        with args.export_cad.open("x", encoding="utf-8") as out:
            json.dump(profile, out, allow_nan=False, indent=2)
            out.write("\n")
    print(json.dumps(result, allow_nan=False, indent=2))


if __name__ == "__main__":
    main()
