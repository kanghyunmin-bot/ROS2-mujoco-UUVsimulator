"""Generate offline CPU motor and displacement reference data in a new directory."""

from __future__ import annotations

import argparse
import csv
from datetime import datetime, timezone
from html import escape
import json
import math
from pathlib import Path
import subprocess
import sys

import mujoco
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "uuv_mujoco"))
from physics.hull import buoyancy_world  # noqa: E402
from physics.sim_profile_helpers import load_sim_profiles  # noqa: E402
from physics.t200 import T200  # noqa: E402
from sim.physics.displacement_geometry import displacement_geometry  # noqa: E402
from sim.physics.thruster_inflow import ThrusterInflowConfig  # noqa: E402


def motor_trace(dt, command, duration, *, voltage=14., immersion=1., inflow=0.):
    """Record end-of-step state for an input waveform sampled at step start."""
    if dt <= 0 or duration <= 0:
        raise ValueError("dt and duration must be positive")
    steps = round(duration / dt)
    if not math.isclose(steps * dt, duration, rel_tol=0., abs_tol=1.e-10):
        raise ValueError("duration must contain a whole number of steps")
    motor = T200(inflow=ThrusterInflowConfig(enabled=inflow != 0.))
    rpm = 0.
    rows = []
    for i in range(steps):
        t = i * dt
        pwm = command(t)
        out = motor.step(pwm, voltage, dt, rpm, immersion, inflow)
        rpm = out.rpm
        rows.append(dict(time_s=(i + 1) * dt, pwm_us=pwm, voltage_v=voltage,
                         immersion=immersion, relative_speed_mps=inflow, rpm=rpm,
                         thrust_n=out.thrust_n, torque_nm=out.reaction_torque_nm,
                         current_a=out.current_a, power_w=out.power_w))
    return rows


def table_comparison():
    table_path = ROOT / "uuv_mujoco/config/thruster_performance.json"
    curves = json.loads(table_path.read_text())["curves"]
    motor = T200()
    rows = []
    for curve in curves:
        if curve["voltage_v"] > 20.:
            continue  # 22.2 V is extrapolated and does not supply measured RPM/current.
        for i, pwm in enumerate(curve["pwm_us"]):
            if abs(pwm - 1500.) <= 25.:
                continue
            result = motor.step(pwm, curve["voltage_v"], 5., 0.)
            rows.append(dict(voltage_v=curve["voltage_v"], pwm_us=pwm,
                             table_thrust_n=curve["force_n"][i], model_thrust_n=result.thrust_n,
                             table_rpm=math.copysign(abs(curve["rpm"][i]), pwm - 1500.), model_rpm=result.rpm,
                             table_current_a=curve["current_a"][i], model_current_a=result.current_a))
    return rows


def displacement_sweep(angles=(-.3, 0., .3), heights=None):
    """Evaluate the production sealed proxies and full-submergence normalization."""
    scene = ROOT / "uuv_mujoco/scenes/bluerov2_research_pool_scene.xml"
    config = ROOT / "uuv_mujoco/config/sim_profiles_bluerov2.json"
    profiles, warning = load_sim_profiles(config)
    if warning:
        raise ValueError(warning)
    profile = profiles["bluerov2_displacement"]
    model = mujoco.MjModel.from_xml_path(str(scene))
    hull = displacement_geometry(model, mujoco, profile["displacement_geoms"])
    body = model.body("base_link").id
    mass = float(model.body_subtreemass[body])
    density = float(model.opt.density)
    gravity = abs(float(model.opt.gravity[2]))
    neutral_volume = mass / density
    com_body = model.body_ipos[body].copy()
    cob_body = model.site_pos[model.site("cob_site").id].copy()
    rows = []
    if heights is None:
        heights = np.linspace(-.5, .5, 101)
    for angle in angles:
        c, s = np.cos(angle), np.sin(angle)
        rotation = np.array([[1., 0., 0.], [0., c, -s], [0., s, c]])
        for height in heights:
            origin = np.array([0., 0., float(height)])
            fraction, centroid = hull.submerged(origin, rotation, 0.)
            com = origin + rotation @ com_body
            reference_cob = origin + rotation @ cob_body
            cob = reference_cob + centroid - (origin + rotation @ hull.center)
            cob_shift = cob - reference_cob
            force, moment = buoyancy_world(com, cob, neutral_volume * fraction * profile["buoyancy_scale"],
                                           density, gravity, profile["cob_torque_scale"])
            rows.append(dict(roll_rad=angle, origin_z_m=height, submerged_fraction=fraction,
                             geometric_wet_m3=fraction * hull.volume,
                             normalized_wet_m3=fraction * neutral_volume,
                             cob_x_m=cob[0], cob_y_m=cob[1], cob_z_m=cob[2],
                             cob_shift_x_m=cob_shift[0], cob_shift_y_m=cob_shift[1], cob_shift_z_m=cob_shift[2],
                             buoyancy_n=force[2], roll_moment_nm=moment[0], pitch_moment_nm=moment[1]))
    return rows, dict(parts=len(hull.solids), proxy_volume_m3=hull.volume, neutral_volume_m3=neutral_volume,
                      vehicle_mass_kg=mass, water_density_kg_m3=density, gravity_m_s2=gravity,
                      profile="bluerov2_displacement", scene=str(scene.relative_to(ROOT)),
                      note="Proxy volumes are normalized to preserve fully submerged trim; overlap and CAD fidelity are not verified.")


def write_csv(path, rows):
    with path.open("w", newline="") as output:
        writer = csv.DictWriter(output, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


def write_svg(path, series, xlabel, ylabel, title):
    """Write a dependency-free vector plot for one or more named series."""
    points = [(float(x), float(y)) for _, data in series for x, y in data]
    xmin, xmax = min(x for x, _ in points), max(x for x, _ in points)
    ymin, ymax = min(y for _, y in points), max(y for _, y in points)
    if xmax == xmin:
        xmax += 1.
    if ymax == ymin:
        ymax += 1.
    colors = ("#005a9c", "#d55e00", "#009e73", "#8b4e9b")
    elements = [f'<svg xmlns="http://www.w3.org/2000/svg" width="800" height="480" viewBox="0 0 800 480">',
                '<rect width="800" height="480" fill="white"/>',
                f'<text x="400" y="27" text-anchor="middle" font-family="sans-serif" font-size="17">{escape(title)}</text>',
                '<path d="M 90 50 V 400 H 750" fill="none" stroke="black"/>']
    for index in range(6):
        x, y = 90 + 660 * index / 5, 400 - 350 * index / 5
        elements += [f'<text x="{x}" y="420" text-anchor="middle" font-family="sans-serif" font-size="11">{xmin + (xmax-xmin)*index/5:.3g}</text>',
                     f'<text x="80" y="{y+4}" text-anchor="end" font-family="sans-serif" font-size="11">{ymin + (ymax-ymin)*index/5:.3g}</text>']
    for index, (name, data) in enumerate(series):
        color = colors[index % len(colors)]
        poly = " ".join(f'{90 + 660*(x-xmin)/(xmax-xmin):.2f},{400 - 350*(y-ymin)/(ymax-ymin):.2f}' for x, y in data)
        elements += [f'<polyline points="{poly}" fill="none" stroke="{color}" stroke-width="2"/>',
                     f'<text x="{105 + index*160}" y="455" fill="{color}" font-family="sans-serif" font-size="11">{escape(name)}</text>']
    elements += [f'<text x="420" y="441" text-anchor="middle" font-family="sans-serif" font-size="12">{escape(xlabel)}</text>',
                 f'<text x="17" y="225" transform="rotate(-90 17 225)" text-anchor="middle" font-family="sans-serif" font-size="12">{escape(ylabel)}</text>', '</svg>']
    path.write_text("\n".join(elements) + "\n")


def generate(output):
    output.mkdir(parents=True, exist_ok=False)
    scenarios = {
        "step": lambda t: 1500. if t < .25 else 1700.,
        "reversal": lambda t: 1700. if t < .5 else 1300.,
        "ramp": lambda t: 1100. + 800. * t,
    }
    traces = {name: motor_trace(.001, command, 1.) for name, command in scenarios.items()}
    for name, rows in traces.items():
        write_csv(output / f"motor_{name}.csv", rows)
    conditions = []
    for voltage in (10., 12., 14., 16., 18., 20.):
        for immersion in (0., .5, 1.):
            for flow in (-.5, 0., .5):
                conditions.extend(motor_trace(.01, lambda t: 1700., .2, voltage=voltage,
                                              immersion=immersion, inflow=flow)[-1:])
    write_csv(output / "motor_conditions.csv", conditions)
    comparison = table_comparison()
    write_csv(output / "motor_table_comparison.csv", comparison)
    errors = {key: max(abs(row[f"model_{key}"] - row[f"table_{key}"]) for row in comparison)
              for key in ("thrust_n", "rpm", "current_a")}
    rate_traces = {str(dt): motor_trace(dt, scenarios["step"], 1.) for dt in (.0005, .001, .002)}
    for dt, rows in rate_traces.items():
        write_csv(output / f"motor_step_dt_{dt}.csv", rows)
    rates = {dt: rows[-1] for dt, rows in rate_traces.items()}
    geometry, geometry_meta = displacement_sweep()
    write_csv(output / "displacement.csv", geometry)
    write_svg(output / "motor_response.svg", [(name, [(r["time_s"], r["thrust_n"]) for r in rows])
                                               for name, rows in traces.items()], "Time [s]", "Thrust [N]", "T200 response")
    write_svg(output / "immersion.svg", [(f'roll {angle:g} rad', [(r["origin_z_m"], r["submerged_fraction"])
                  for r in geometry if r["roll_rad"] == angle]) for angle in (-.3, 0., .3)],
              "Body origin height [m]", "Submerged fraction", "Sealed proxy immersion")
    write_svg(output / "cob_shift.svg", [(f'roll {angle:g} rad', [(r["origin_z_m"], r["cob_shift_y_m"])
                  for r in geometry if r["roll_rad"] == angle and r["submerged_fraction"] > 0.])
                  for angle in (-.3, 0., .3)], "Body origin height [m]", "CoB lateral shift [m]",
              "Center of buoyancy shift from submerged trim")
    write_svg(output / "restoring.svg", [(f'roll {angle:g} rad', [(r["origin_z_m"], r["roll_moment_nm"])
                  for r in geometry if r["roll_rad"] == angle]) for angle in (-.3, 0., .3)],
              "Body origin height [m]", "Roll moment [N m]", "Buoyancy moment about COM")
    git = lambda *args: subprocess.check_output(["git", "-C", str(ROOT), *args], text=True).strip()
    metadata = dict(created_utc=datetime.now(timezone.utc).isoformat(), commit=git("rev-parse", "HEAD"),
                    working_tree_status=git("status", "--short"), device="CPU", solver="none; offline module evaluation",
                    timestep_s={"waveforms": .001, "condition_sweep": .01,
                                "sample_rate_comparison": [.0005, .001, .002]},
                    warmup="None; motor starts at rest", repeats=1,
                    geometry=geometry_meta, measured_table_source="T200-Public-Performance-Data-10-20V-September-2019.xlsx, via checked-in JSON",
                    table_max_absolute_error=errors, sample_rate_final_state=rates,
                    table_rpm_convention="Manufacturer magnitude signed by PWM direction for comparison",
                    assumptions=["Motor time constants 0.04/0.06 s are uncalibrated priors.",
                                 "Inflow correction is an uncalibrated optional model.",
                                 "Steady table agreement reuses the calibration table and is not independent validation.",
                                 "No sensor, controller, hydrodynamic solver, or real vehicle was run."])
    (output / "metadata.json").write_text(json.dumps(metadata, indent=2, allow_nan=False) + "\n")
    return metadata


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path, help="New output directory")
    options = parser.parse_args()
    generate(options.output)


if __name__ == "__main__":
    main()
