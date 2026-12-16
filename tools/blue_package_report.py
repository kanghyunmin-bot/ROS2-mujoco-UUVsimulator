"""Summarize a passive BlueROV2 application recording, preserving failures and omissions."""
import argparse
import json
import math
from pathlib import Path

import numpy as np


def timing(rows, start_ns):
    """Report ordering over the complete recording and cadence after warmup."""
    stamps = np.array([r[0] for r in rows], dtype=np.int64)
    delta = np.diff(stamps)
    selected = stamps[stamps >= start_ns]
    valid = len(selected) > 1 and selected[-1] > selected[0] and np.all(np.diff(selected) >= 0)
    return dict(count=len(rows), zero=int(np.sum(stamps == 0)), duplicate=int(np.sum(delta == 0)),
                backward=int(np.sum(delta < 0)), steady_count=len(selected),
                hz=float(1e9*(len(selected)-1)/(selected[-1]-selected[0])) if valid else None,
                max_gap_ms=float(np.max(np.diff(selected))*1e-6) if valid else None)


def paired_depth(pressure, depth):
    """Compare only matching stamps, cancelling the converter's initial depth reference."""
    measured = {t: p for t, _, p in pressure}
    offsets = [z + measured[t] / 9806.65 for t, _, z in depth if t in measured]
    return dict(paired=len(offsets), pressure_count=len(pressure), depth_count=len(depth),
                max_error_m=max((abs(z - offsets[0]) for z in offsets), default=None))


def interruption(rc, pwm, states):
    """Inspect the longest observed gap after an active RC command and before input resumes."""
    gaps = [(a[0], b[0]) for a, b in zip(rc, rc[1:])
            if b[0] - a[0] >= 1_000_000_000 and any(x not in (0, 1500, 65535) for x in a[1][2:6])]
    if not gaps:
        return None
    start, end = max(gaps, key=lambda ab: ab[1] - ab[0])
    outputs = [r for r in pwm if start <= r[0] < end]
    feedback = [r for r in states if start <= r[0] < end]

    def sustained(rows, condition):
        since = None
        for row in rows:
            if not condition(row):
                break
            since = (row[0] - start) * 1.e-9
        return since

    moving = any(len(r[2]) >= 6 and r[2][:6] != [1500]*6 for r in outputs)
    prior = next((s for s in reversed(states) if s[0] <= start), None)
    armed = prior is not None and prior[2] and prior[3]
    return dict(start_s=start*1.e-9, gap_s=(end-start)*1.e-9, observed_pwm=len(outputs),
                observed_states=len(feedback), active_output_seen=moving,
                neutral_s=sustained(reversed(outputs), lambda r: r[2][:6] == [1500]*6) if moving else None,
                disarmed_s=sustained(reversed(feedback), lambda r: r[2] and not r[3]) if armed else None)


def bottom_lock(driver, twists):
    """Count valid-to-invalid runs and recovery through the actual twist bridge."""
    forwarded = {row[0] for row in twists}
    locked = waiting = False
    losses = recovered = invalid = leaked = 0
    for row in driver:
        if not row[3]:
            invalid += 1
            leaked += int(row[0] in forwarded)
            if locked:
                losses += 1
                waiting = True
                locked = False
        elif row[0] in forwarded:
            if waiting:
                recovered += 1
                waiting = False
            locked = True
    return dict(losses=losses, recovered=recovered, invalid_reports=invalid, invalid_twists=leaked)


def clock_epochs(rows, period_ns=10_000_000):
    """Split only on clock rewinds and count exact missing 100 Hz ticks separately."""
    if period_ns <= 0:
        raise ValueError("Expected a positive clock period")
    epochs = []
    previous = None
    for row in rows:
        stamp = row[0]
        if previous is None or stamp < previous:
            epochs.append(dict(first_ns=stamp, count=0, zero=0, duplicate=0, missing=0, off_grid=0))
        else:
            intervals, remainder = divmod(stamp - previous, period_ns)
            epochs[-1]["duplicate"] += int(stamp == previous)
            epochs[-1]["off_grid"] += int(bool(remainder))
            if not remainder:
                epochs[-1]["missing"] += max(0, intervals - 1)
        previous = stamp
        epochs[-1]["count"] += 1
        epochs[-1]["zero"] += int(stamp == 0)
        epochs[-1]["last_ns"] = stamp
    return epochs


def fused_stamps(imu, packets):
    """Compare stamp multisets without assuming callback order or discarding repeats."""
    from collections import Counter

    source = [row[2] * 1_000_000 for row in packets if row[1] in (30, 31)]
    fused = Counter(row[0] for row in imu)
    boot = Counter(source)
    return dict(changed_at_same_stamp=sum(a[0] == b[0] and a[2:] != b[2:] for a, b in zip(imu, imu[1:])),
                source_count=len(source), source_duplicate=sum(a == b for a, b in zip(source, source[1:])),
                source_backward=sum(a > b for a, b in zip(source, source[1:])),
                unmatched_fused=sum((fused - boot).values()) if source else None,
                unmatched_source=sum((boot - fused).values()) if source else None)


def report(recording, warmup_s):
    """Keep sensor timing, wiring, control interruption and final state separate."""
    if not math.isfinite(warmup_s) or warmup_s < 0:
        raise ValueError("Invalid simulation warmup")
    data = recording["data"]
    clock = data["/clock"]
    if not clock or not any(r[0] > 0 for r in clock):
        raise ValueError("Missing simulation clock")
    topics = ("/clock", "/dvl/data", "/dvl/twist", "/bar30/fluid_pressure", "/depth/pose",
              "/mavros/imu/data", "/odometry/filtered", "/mavros/state", "/mavros/rc/out")
    stats = {k: timing(data[k], round(warmup_s * 1e9)) for k in topics}
    publishers = {k: [p[0] for p in recording["publishers"][k]] for k in (*topics, "/mavros/rc/override")}
    driver = {r[0]: r for r in data["/dvl/data"]}
    twist = data["/dvl/twist"]
    matches = sum(t in driver and driver[t][3] and frame == driver[t][1] == "dvl_link"
                  and driver[t][2] == velocity for t, frame, velocity in twist)
    odom = data["/odometry/filtered"]
    # Earlier recordings contain diagonals only. Missing evidence stays explicit.
    checked = sum(len(r) > 9 for r in odom)
    invalid = sum((len(r) > 9 and r[9] is not True) or r[1] != "odom" or r[4] != "base_link" or
                  not all(math.isfinite(x) for field in (2, 3, 5, 6, 7, 8) for x in r[field])
                  or min(*r[6], *r[7]) < 0 or abs(math.hypot(*r[5])-1.) > 1.e-5 for r in odom)
    states, pwm = data["/mavros/state"], data["/mavros/rc/out"]
    return dict(warmup_end_sim_s=warmup_s, topics=stats, publishers=publishers,
                clock_epochs=clock_epochs(clock),
                fused_stamps=fused_stamps(data["/mavros/imu/data"], data.get("/uas1/mavlink_source", ())),
                ekf_subscriptions=recording["ekf"], invalid_odometry=invalid,
                full_covariance_checked=checked,
                depth=paired_depth(data["/bar30/fluid_pressure"], data["/depth/pose"]),
                bottom_lock=bottom_lock(data["/dvl/data"], twist),
                matched_twists=matches, unmatched_twists=len(twist)-matches,
                interruption=interruption(data["/mavros/rc/override"], pwm, states),
                last_state=states[-1] if states else None, last_pwm=pwm[-1][2][:6] if pwm else None)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("recording", type=Path)
    parser.add_argument("--warmup", type=float, default=0., help="Exclude stamps below this simulation time in seconds from rates")
    args = parser.parse_args()
    print(json.dumps(report(json.loads(args.recording.read_text()), args.warmup), indent=2, allow_nan=False))
