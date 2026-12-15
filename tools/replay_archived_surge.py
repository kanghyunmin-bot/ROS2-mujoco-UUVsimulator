"""Recheck the April eight-thruster archive with a constrained MuJoCo surge model.

The two-second intervals and two effective surge profiles were chosen in the
archive. This diagnostic cannot qualify a six-axis vehicle or an ESC curve.
It never writes a vehicle result or feeds observations to a running system.
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path
import xml.etree.ElementTree as ET

import mujoco as mj
import numpy as np

from tools.vehicle_inputs import cal
from tools.ut27_results import table
from sim.physics.thruster_voltage import force_curve_at_voltage, measured_voltage_surface

# Final RC_OUT order and installation signs from the archived April replay.
NAMES = ("yaw_rf", "yaw_lf", "yaw_rr", "yaw_lr", "ver_rf", "ver_lf", "ver_rr", "ver_lr")
SIGNS = np.array([-1, -1, 1, 1, -1, 1, 1, -1])
DT = .0005


def vehicle(root, scene, mass):
    """Import the visual hull, thrust sites and eight motors, with only surge free."""
    tree = ET.parse(scene)
    original = tree.find("./worldbody/body[@name='base_link']")
    if original is None or original.find("inertial") is None:
        raise ValueError("Expected base_link with explicit inertia")
    doc = ET.Element("mujoco", model="April constrained surge diagnostic")
    ET.SubElement(doc, "option", gravity="0 0 0", timestep=str(DT))
    assets = ET.SubElement(doc, "asset")
    body = ET.SubElement(ET.SubElement(doc, "worldbody"), "body", name="base_link")
    ET.SubElement(body, "joint", type="slide", axis="1 0 0")
    inertia = original.find("inertial")
    inertia.set("mass", str(mass))
    body.append(inertia)
    for geom in original.findall("geom"):
        key = geom.get("mesh", "")
        if key.startswith("body_2026_visual_"):
            asset = tree.find(f"./asset/mesh[@name='{key}']")
            if asset is None or not asset.get("file"):
                raise ValueError(f"Missing archived mesh reference {key}")
            path = (root / Path(asset.get("file")).relative_to("/workspace")).resolve()
            if not path.is_relative_to(root) or not path.is_file():
                raise ValueError(f"Missing local hull mesh {key}")
            assets.append(ET.Element("mesh", name=key, file=str(path)))
            body.append(geom)
    motors = ET.SubElement(doc, "actuator")
    for name in NAMES:
        site = original.find(f"site[@name='thr_{name}']")
        motor = tree.find(f"./actuator/motor[@name='{name}']")
        if site is None or motor is None or motor.get("site") != "thr_" + name:
            raise ValueError(f"Expected installed thrust site and motor for {name}")
        body.append(site)
        motors.append(motor)
    model = mj.MjModel.from_xml_string(ET.tostring(doc, encoding="unicode"))
    if model.nmesh == 0 or model.nu != 8 or model.nv != 1 or not np.isclose(model.body_mass[1], mass):
        raise ValueError("Unexpected constrained vehicle")
    return model


def endpoint(dvl, t):
    rows = dvl[np.abs(dvl[:, 0] - t) <= .2]
    if len(rows) < 2 or not np.isfinite(rows[:, [1, 5]]).all() or np.any(rows[:, 5] < .5):
        raise ValueError("Missing valid DVL endpoint samples")
    return float(np.median(rows[:, 1]))


def inputs(rc, start, count, surface):
    """Use only preceding PWM packets and a declared fixed 20 V sensitivity case."""
    times = start + np.arange(count) * DT
    index = np.searchsorted(rc[:, 0], times, side="right") - 1
    if np.any(index < 0) or np.any(times - rc[index, 0] > .8):
        raise ValueError("Sparse diagnostic PWM lacks support")
    pwm = rc[index, 1:9]
    if pwm.shape[1] != 8 or not np.all((pwm >= 1100) & (pwm <= 1900) & (pwm == np.rint(pwm))):
        raise ValueError("Invalid eight-channel PWM")
    delta = (pwm - 1500.) * SIGNS
    curve = force_curve_at_voltage(surface, 20.)
    return np.where(np.abs(delta) <= 25, 0., np.interp(1500 + delta, surface["pwm"], curve))


def run(root, output):
    root = root.resolve()
    archive = root / "outputs/notion-crossbag-20260915"
    reference = json.loads((archive / "fixed_response_report.json").read_text())
    scene = "outputs/horizontal-identification-20260912/clearance_tank.xml"
    curves = "uuv_mujoco/current/config/thruster_performance.json"
    if not {scene, curves}.issubset(reference["model_sha256"]):
        raise ValueError("Missing scene or performance table fingerprint")
    for key, digest in reference["model_sha256"].items():
        path = (root / key).resolve()
        if not path.is_relative_to(root) or cal.sha256(path) != digest:
            raise ValueError(f"Archived input changed: {key}")
    surface = measured_voltage_surface(json.loads((root / curves).read_text()))
    settings = reference["models"]
    model = vehicle(root, root / scene, settings["nominal"]["mass_kg"])
    rows, sources = [], {}
    for trial, folder in [("21-46-20", root / "outputs/real-bag-audit-20260911"),
                          ("21-40-11", archive / "21-40-11/extracted")]:
        stats = json.loads((folder / "profile.json").read_text())
        origin = min(v["start"] for v in stats.values())
        sources[trial] = cal.sha256(folder / "numeric.npz")
        with np.load(folder / "numeric.npz") as saved:
            rc, dvl = saved["__mavros__rc__out"], saved["__dvl__data"]
        for data in (rc, dvl):
            data[:, 0] -= origin
            if not np.isfinite(data[:, 0]).all() or np.any(np.diff(data[:, 0]) <= 0):
                raise ValueError("Unordered recording")
        segments = reference["bags"][trial]["windows"]
        if len(segments) != (1 if trial == "21-46-20" else 4):
            raise ValueError("Expected the five archived intervals")
        for segment in segments:
            start, end = segment["start_s"], segment["end_s"]
            if not np.isclose(end - start, 2.):
                raise ValueError("Expected 2 s windows")
            initial, actual = endpoint(dvl, start), endpoint(dvl, end)
            if not np.allclose([initial, actual], [segment["start_velocity_mps"], segment["end_velocity_mps"]]):
                raise ValueError("DVL endpoints changed")
            forces = inputs(rc, start, round(2. / DT), surface)
            for name in ("nominal", "frozen"):
                params = settings[name]
                if not np.isclose(params["mass_kg"], model.body_mass[1]):
                    raise ValueError("Inconsistent effective mass")
                state = mj.MjData(model)
                state.qvel[0] = initial
                for force in forces * params["gain"]:
                    state.ctrl[:] = force
                    u = state.qvel[0]
                    state.qfrc_applied[0] = -params["quadratic_drag"] * u * abs(u)
                    mj.mj_step(model, state)
                error = float(state.qvel[0]) - actual
                rows.append(dict(trial=trial, profile=name, start_s=start, measured_m_s=actual,
                                 predicted_m_s=float(state.qvel[0]), residual_m_s=error,
                                 archive_delta_m_s=error - segment[f"{name}_20V_zoh_error"]))
    summary = []
    for trial in sources:
        for name in ("nominal", "frozen"):
            errors = [r["residual_m_s"] for r in rows if r["profile"] == name and r["trial"] == trial]
            summary.append(dict(trial=trial, profile=name, n=len(errors),
                                rmse_m_s=float(np.sqrt(np.mean(np.square(errors))))))
    output.mkdir(parents=True, exist_ok=False)
    table(output, "windows", rows)
    table(output, "summary", summary)
    cal_settings = dict(archive_sha256=cal.sha256(archive / "fixed_response_report.json"),
                        models=settings, numeric_sha256=sources, model_sha256=reference["model_sha256"],
                        scene_meshes=model.nmesh, dt_s=DT, pwm_order=NAMES, signs=SIGNS.tolist(),
                        estimated_esc_voltage=False, assumed_esc_v=20., control="previous received PWM",
                        limitation="Reused straight intervals and archived coefficients. One free axis only.")
    (output / "settings.json").write_text(json.dumps(cal_settings, indent=2) + "\n")
    print(json.dumps(summary, indent=2))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("archive", type=Path)
    parser.add_argument("output", type=Path)
    opts = parser.parse_args()
    run(opts.archive, opts.output)
