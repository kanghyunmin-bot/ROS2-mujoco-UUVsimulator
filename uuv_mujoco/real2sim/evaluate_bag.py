"""Locked onboard-only evaluation of BlueROV2 PWM replays, without parameter fitting."""
from pathlib import Path
import argparse
import json
from importlib.metadata import version
import os
import sys
import time
import numpy as np

from onboard_bag import read_trial, EVALUATION, RESERVED
from replay_recorded_pwm_plant import create_runtime, RUNTIME, sha256
sys.path.insert(0, str(RUNTIME))

# Match hydrostatic pressure to the replay tank, independently of mjOption.density
# which is zero after the custom-fluid contract disables MuJoCo drag.
SURFACE_PA = 103520.0  # DFKI v3 reference from prepare_dfki_bluerov2
RHO = 1000.0  # both the CFD case and the replay tank use fresh water
G = 9.80665
DURATION = 10.
FRACTIONS = (0., 1/3, 2/3)


class _Receiver:
    def __init__(self):
        self.samples = {"bar30": [], "imu": []}

    def publish(self, owner, state, data, general_due):
        from bridge.zenoh_sensors import measurements
        for key, packet in measurements(owner, state):
            if key in self.samples:
                value = [packet["pressure_pa"]] if key == "bar30" else packet["gyro_rad_s"]
                self.samples[key].append([packet["capture_s"], *value])

    def close(self):
        pass


def _last(a, t):
    i = a[:, 0].searchsorted(t, side="right") - 1
    if i < 0 or t-a[i, 0] > .25:
        raise ValueError("Missing causal input")
    return a[i, 1:]


def _residual(samples, real, t0, cols, origin):
    a = np.asarray(samples, dtype=float)
    if len(a) < 2 or not np.isfinite(a).all():
        raise ValueError("No finite modeled measurements")
    t = a[:, 0] - origin
    if np.any(np.diff(t) <= 0) or np.any(np.diff(t) > .25) or t[-1] < DURATION-.25:
        raise ValueError("Incomplete measurement stream")
    return np.column_stack([t] + [a[:, i+1]-np.interp(t+t0, real[:, 0], real[:, c])
                                  for i, c in enumerate(cols)])


def _summary(error):
    return dict(n=len(error), rmse=np.sqrt(np.mean(error**2, axis=0)).tolist(),
                bias=np.mean(error, axis=0).tolist(), mae=np.mean(abs(error), axis=0).tolist())


def _replay(streams, t0, folder, profile, engine):
    import run_uuv_mujoco as runner
    from bridge.sensor_runtime import SensorRuntime
    folder.mkdir(parents=True, exist_ok=False)
    rc, att, press, bat = (streams[k] for k in ("rc-out", "attitude", "pressure2", "battery"))
    seed = _last(att, t0)
    depth = (_last(press, t0)[0]-SURFACE_PA)/(RHO*G)
    if not .15 < depth < 7.75:
        raise ValueError("Pressure outside replay tank")
    v = bat[bat[:,0] > t0].copy()
    v[:,0] -= t0
    volt = folder/"voltage.csv"
    np.savetxt(volt, np.vstack(([0., *_last(bat, t0)], v)), delimiter=",",
               header="sim_time,voltage_v", comments="")
    args = runner.build_parser().parse_args([
        "--headless", "--engine", engine, "--vehicle", "bluerov2_standard",
        "--scene", str(RUNTIME/"scenes/bluerov2_dfki_scene.xml"),
        "--profile", profile, "--pwm-layout", "dfki",
        "--initial-bar30-depth-m", str(depth), "--initial-rpy-rad", *map(str, seed[:3]),
        "--hold-initial-depth-until-release", "--release-angular-velocity-body", *map(str, seed[3:]),
        "--release-linear-velocity-body", "0", "0", "0", "--thruster-voltage-trace", str(volt.resolve())])
    _, initial, _, setup, steps, _ = create_runtime(args)
    bridge = SensorRuntime(initial.model, lambda *args: None, enable_ping360=False, sensor_hz=100.)
    if bridge._bar30_water_density != initial.scene_fluid_density or bridge._bar30_water_density != RHO:
        raise ValueError("Bar30 and fluid density must match")
    receiver = bridge.native_sensors = _Receiver()
    plant, data = setup.physics.sitl_servo_runtime, initial.data
    origin = float(data.time)
    i = rc[:, 0].searchsorted(t0, side="right")
    plant.on_packet(_last(rc, t0).astype(int).tolist())
    contact_steps = 0
    try:
        if not initial.initial_depth_runtime.release("onboard-only replay"):
            raise RuntimeError("Failed release")
        dt = initial.model.opt.timestep
        for _ in range(round(DURATION/dt)):
            t = t0 + data.time-origin
            while i < len(rc) and rc[i, 0] <= t:
                plant.on_packet(rc[i, 1:].astype(int).tolist())
                i += 1
            plant.last_wall["value"] = time.monotonic()
            steps.run_step(False, publish_ros=False)
            contact_steps += int(data.ncon > 0)
            bridge.publish(data)
    finally:
        bridge.shutdown()
    pressure = _residual(receiver.samples["bar30"], press, t0, [1], origin)
    rates = _residual(receiver.samples["imu"], att, t0, [4, 5, 6], origin)
    np.savetxt(folder/"pressure.csv", pressure, delimiter=",", header="t_s,residual_pa", comments="")
    np.savetxt(folder/"rates.csv", rates, delimiter=",", header="t_s,wx_rad_s,wy_rad_s,wz_rad_s", comments="")
    return dict(start_s=float(t0), timestep_s=float(dt), contact_steps=contact_steps, pressure_pa=_summary(pressure[:,1:]),
                relative_depth_m=_summary((pressure[:,1:]-pressure[0,1:])/(RHO*G)),
                rates_rad_s=_summary(rates[:,1:]))


def evaluate(bag, out, profile, engine="newton-mujoco"):
    """Run three non-overlapping fixed windows. Never fit on recorded outputs."""
    os.environ.update(ROS2_UUV_BAR30_WATER_DENSITY=str(RHO), ROS2_UUV_BAR30_GRAVITY=str(G),
                      ROS2_UUV_BAR30_SURFACE_PRESSURE_PA=str(SURFACE_PA),
                      UUV_RUN_MODE="plant_replay", ROS2_UUV_ALLOW_RCOUT_PLANT_OVERRIDE="1",
                      ROS2_UUV_SITL_ALLOW_DIRECT_CMD="0", UUV_STARTUP_ALIGNMENT_HOLD="0",
                      UUV_MJ_THRUSTER_DEBUG_CSV="", UUV_REAL_START_SEED_THRUSTER_STATE="0")
    src = json.loads((bag/"source.json").read_text())
    if bag.name not in EVALUATION or src["trial"] != bag.name or bag.name in RESERVED:
        raise ValueError("Only preassigned DFKI evaluation runs are supported")
    streams = read_trial(bag)
    start = max(a[0,0] for a in streams.values())
    end = min(a[-1,0] for a in streams.values())
    if end-start < 3*DURATION:
        raise ValueError("Need nonoverlapping windows")
    rows = [_replay(streams, start+f*(end-start), out/str(i), profile, engine)
            for i, f in enumerate(FRACTIONS)]
    result = dict(source=src, profile=profile, seconds=DURATION,
                  engine=engine, versions={k: version(k) for k in ("mujoco", "newton", "warp-lang")},
                  config_sha256=sha256(RUNTIME/"config/sim_profiles_bluerov2.json"),
                  bag_sha256=[sha256(p) for p in sorted(bag.glob("*.db3"))], windows=rows)
    (out/"scores.json").write_text(json.dumps(result, indent=2, allow_nan=False))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bag", type=Path)
    parser.add_argument("out", type=Path)
    parser.add_argument("--profile", choices=["bluerov2_standard", "bluerov2_cfd"], required=True)
    from physics.engines import DEFAULT_ENGINE, ENGINES
    parser.add_argument("--engine", choices=ENGINES, default=DEFAULT_ENGINE)
    opts = parser.parse_args()
    evaluate(opts.bag, opts.out, opts.profile, opts.engine)
