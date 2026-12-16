"""Audit a local Standard trial using preserved ROS, adapter and plant timestamps."""
import argparse
from collections import Counter
import json
import math
from pathlib import Path

import numpy as np

from tools.blue_package import check_standard_sitl, read_params
from tools.blue_package_report import fused_stamps, report, timing
from tools.step_report import summarize


def clock_path(path, observed, start, seconds):
    """Compare both sides of the adapter on one uninterrupted 100 Hz interval."""
    if not (math.isfinite(seconds) and seconds > 0 and math.isfinite(start) and start >= 0):
        raise ValueError("Expected a positive interval and nonnegative start")
    lo, hi = round(start * 1e9), round((start + seconds) * 1e9)
    trace = np.loadtxt(path, delimiter=",", skiprows=1, dtype=np.int64, ndmin=2)
    if trace.shape[1] != 5 or np.any(trace[:, 4] < trace[:, 3]):
        raise ValueError("Invalid adapter clock trace")
    selected = trace[(trace[:, 2] >= lo) & (trace[:, 2] < hi)]
    stamps = [r[0] for r in observed if lo <= r[0] < hi]
    adapter = selected[:, 2].tolist()
    expected = round(seconds * 100)
    errors = int(np.count_nonzero(np.diff(selected[:, 1]) != 1))
    missed = sum((Counter(adapter) - Counter(stamps)).values())
    extra = sum((Counter(stamps) - Counter(adapter)).values())
    continuous = (len(adapter) == len(stamps) == expected and expected > 0 and not errors
                  and len(set(selected[:, 0].tolist())) == 1 and adapter == stamps
                  and all(b - a == 10_000_000 for a, b in zip(stamps, stamps[1:])))
    delay = (selected[:, 4] - selected[:, 3]) * 1.e-6
    return dict(expected=expected, adapter=len(adapter), observer=len(stamps), sequence_errors=errors,
                observer_missing=missed, observer_extra=extra, continuous=continuous,
                receipt_to_publish_p99_ms=float(np.percentile(delay, 99)) if len(delay) else None)


def stimulus(rows, start, seconds):
    """Count non-neutral command samples per complete 10 s window including the outage."""
    bins = [0] * int(seconds // 10)
    for stamp, channels in rows:
        index = math.floor((stamp * 1.e-9 - start) / 10)
        if 0 <= index < len(bins) and any(c not in (0, 1500, 65535) for c in channels[2:6]):
            bins[index] += 1
    return dict(active_samples=bins, inactive_windows=bins.count(0))


def segments(data, start, seconds, width=30):
    """Show filter output and latest observed clock minus FCU time in consecutive bins."""
    bins = math.ceil(seconds / width)
    counts = [0] * bins
    offsets = [[] for _ in counts]
    lo, hi = round(start * 1.e9), round((start + seconds) * 1.e9)
    for row in data["/odometry/filtered"]:
        if lo <= row[0] < hi:
            counts[(row[0] - lo) // (width * 10**9)] += 1
    for _, message, boot_ms, clock in data["/uas1/mavlink_source"]:
        if message in (30, 31) and lo <= clock < hi:
            offsets[(clock - lo) // (width * 10**9)].append((clock - boot_ms * 10**6) / 1.e6)
    result = []
    for index, (count, values) in enumerate(zip(counts, offsets)):
        duration = min(width, seconds - index * width)
        result.append(dict(start_s=start + index * width, duration_s=duration, ekf_hz=count / duration,
                           median_offset_ms=float(np.median(values)) if values else None))
    return result


def responses(data):
    """Check measured body velocity (m/s) or angular rate (rad/s) and plant drive."""
    checks = []
    for start, axis, sign in ((18, 0, 1), (22, 1, 1), (26, 2, -1), (30, 2, 1), (43, 0, -1)):
        lo, hi = (start + .25) * 1.e9, (start + (1. if start == 43 else 1.5)) * 1.e9
        topic = "/mavros/imu/data" if start == 30 else "/dvl/velocity"
        samples = [r[2][axis] for r in data[topic] if lo <= r[0] < hi]
        motors = [r[2][:6] for r in data["/mavros/rc/out"] if lo <= r[0] < hi and len(r[2]) >= 6]
        motion = float(np.mean(samples)) if samples else None
        deviation = float(np.max(np.abs(np.median(motors, axis=0) - 1500))) if motors else 0.
        checks.append(dict(start_s=start, topic=topic, axis=axis, sign=sign, mean=motion,
                           pwm_deviation_us=deviation,
                           passed=motion is not None and motion * sign > .08 and deviation > 40.))
    return checks


def window_stamps(imu, packets, lo, hi):
    """Compare by FCU time on both sides, independently of observer callback boundaries."""
    return fused_stamps([row for row in imu if lo <= row[0] < hi],
                        [row for row in packets if lo <= row[2] * 1_000_000 < hi])


def integrity(result):
    """Score observed integrity only. Review estimator cadence and computation separately."""
    sources = result["publishers"]
    ekf = {topic for topic, _ in result["ekf_subscriptions"] or []}
    children = result["static_children"]
    stamps = result["fused_stamps"]
    loss = result["interruption"] or {}
    depth = result["depth"]
    topics = result["topics"]
    return dict(
        clock=result["clock"]["continuous"] and len(result["clock_epochs"]) == 1,
        coverage=all(row["span_s"] >= result["window_s"] - (2 if name == "/mavros/state" else 1)
                     for name, row in topics.items()),
        order=all(not (row["zero"] or row["backward"] or row["duplicate"]) for row in topics.values()),
        fused=bool(stamps and stamps["source_count"] and not stamps["unmatched_fused"]
                   and not stamps["unmatched_source"] and not stamps["source_duplicate"]
                   and not stamps["source_backward"]),
        sensors=(result["ping_gaps"] == result["unmatched_twists"] == result["bottom_lock"]["invalid_twists"] == 0
                 and depth["paired"] == depth["pressure_count"] == depth["depth_count"] > 0
                 and depth["max_error_m"] < 1.e-10),
        graph=(all(len(nodes) == 1 for nodes in sources.values())
               and sources.get("/mavros/rc/override") == ["joy_to_mavros_node"]
               and sources.get("/mavros/imu/data") == ["imu"]
               and sources.get("/odometry/filtered") == ["ekf_filter_node"]
               and ekf == {"/clock", "/dvl/twist", "/depth/pose", "/mavros/imu/data", "/parameter_events", "/set_pose"}
               and children.get("bar30_link") == children.get("dvl_link") == 1
               and all(n == 1 for n in children.values())),
        state=result["invalid_odometry"] == 0 and result["full_covariance_checked"] == result["odometry_count"] > 0,
        commands=(result["stimulus"]["inactive_windows"] == 0 and all(x["passed"] for x in result["responses"])),
        outage=loss.get("neutral_s") is not None and loss.get("disarmed_s") is not None,
        shutdown=result["last_pwm"] == [1500]*6 and (result["last_state"] or [])[2:4] == [True, False])


def audit(folder, seconds, start=14.):
    """Keep packet integrity, estimated motion, command coverage and deadlines separate."""
    check_standard_sitl(read_params(folder / "params.json"))
    recording = json.loads((folder / "live.json").read_text())
    data = recording["data"]
    package = report(recording, start)
    clocks = clock_path(folder / "clock.csv", data["/clock"], start, seconds)
    controls = stimulus(data["/mavros/rc/override"], start, seconds)
    performance = summarize(folder / "steps.bin", start, seconds)
    performance.pop("full_5s_hz")
    for key, count in (("over_pct", "compute_over_budget"), ("late_pct", "late_finishes")):
        performance[key] = 100 * performance[count] / performance["completed"]
    performance["passed"] = (performance["dt_s"] == .0005 and performance["hz"] >= 2000
                             and .99 <= performance["rtf"] <= 1.01 and performance["compute_ms"]["p99"] <= .5
                             and performance["over_pct"] < 1.)
    lo, hi = round(start * 1.e9), round((start + seconds) * 1.e9)
    topics = {}
    for name in (*package["topics"], "/uuv/ping360/echo"):
        rows = [row for row in data[name] if lo <= row[0] < hi]
        topics[name] = timing(rows, lo)
        topics[name]["span_s"] = (rows[-1][0] - rows[0][0]) * 1.e-9 if rows else 0.
    echo = [row for row in data["/uuv/ping360/echo"] if lo <= row[0] < hi]
    ping_gaps = sum(b[1] != a[1]+1 for a, b in zip(echo, echo[1:]))
    attitude = [row for row in data["/uas1/mavlink_source"] if row[1] in (30, 31) and lo <= row[3] < hi]
    offsets = [(r[3] - r[2] * 1_000_000) / 1.e6 for r in attitude]
    result = dict(window_s=seconds, warmup_s=start, clock=clocks, stimulus=controls, timing=performance,
                  responses=responses(data), topics=topics, ping_gaps=ping_gaps,
                  segments=segments(data, start, seconds),
                  clock_minus_boot_ms_p0_p50_p99_p100=np.percentile(offsets, [0, 50, 99, 100]).tolist()
                  if offsets else None)
    result["static_children"] = dict(Counter(row[1] for row in data["/tf_static"]))
    for key in ("publishers", "ekf_subscriptions", "invalid_odometry", "full_covariance_checked",
                "unmatched_twists", "bottom_lock", "depth", "fused_stamps", "interruption",
                "last_pwm", "last_state", "clock_epochs"):
        result[key] = package[key]
    result["window_fused_stamps"] = window_stamps(data["/mavros/imu/data"], data["/uas1/mavlink_source"], lo, hi)
    result["odometry_count"] = len(data["/odometry/filtered"])
    result["integrity"] = integrity(result)
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", type=Path)
    parser.add_argument("--seconds", type=int, required=True)
    parser.add_argument("--warmup", type=float, default=14.)
    args = parser.parse_args()
    print(json.dumps(audit(args.folder, args.seconds, args.warmup), indent=2, allow_nan=False))


if __name__ == "__main__":
    main()
