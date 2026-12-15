"""Report dynamic station timing and control evidence for each recorded trial."""

import argparse
import json
import math
from pathlib import Path
import re

import numpy as np

from tools.step_report import summarize


SENSORS = ("imu", "bar30", "dvl", "ping360")


def _count(value, name, *, minimum=0):
    if isinstance(value, bool) or not isinstance(value, int) or value < minimum:
        raise ValueError(f"Invalid {name}")
    return value


def trial(directory):
    """Validate a dynamic trial and summarize its own measured timing interval."""
    directory = Path(directory)
    revision = (directory / "revision.txt").read_text().strip()
    if re.fullmatch(r"[a-f0-9]{40}|[a-f0-9]{64}", revision) is None:
        raise ValueError("Invalid revision")
    saved = json.loads((directory / "timing.json").read_text())
    station = json.loads((directory / "station.json").read_text())
    if station["device"] not in ("cpu", "cuda") or type(station["cuda_graph"]) is not bool:
        raise ValueError("Invalid device or graph setting")
    if station["device"] == "cpu" and station["cuda_graph"]:
        raise ValueError("CUDA Graph requires CUDA")
    if not isinstance(station["engine"], str) or not station["engine"]:
        raise ValueError("Missing engine")
    trace = directory / "steps.bin"
    size = trace.stat().st_size
    if size < 64 or size % 32:
        raise ValueError("Incomplete timing trace")
    timing = summarize(trace, saved["warmup_s"], saved["wall_s"])
    # The stored report is generated directly from these same data and window.
    if timing != saved or not math.isclose(timing["dt_s"], .0005, abs_tol=1e-12):
        raise ValueError("Saved timing disagrees with the 2 kHz trace")
    raw = np.memmap(trace, dtype="=f8", mode="r", shape=(size // 32, 4))
    begin = raw[0, 1] + timing["warmup_s"]
    duration = timing["wall_s"]
    dynamic = station["dynamic"]
    if (not math.isclose(begin, dynamic["start_monotonic_s"], abs_tol=1e-6, rel_tol=0)
            or not math.isfinite(dynamic["elapsed_s"]) or dynamic["elapsed_s"] < duration):
        raise ValueError("Dynamic control interval disagrees with trace window")
    clock = station["timing"]
    if (not math.isfinite(clock["wall_s"]) or clock["wall_s"] < duration
            or _count(clock["clock_messages"], "clock messages") < 2):
        raise ValueError("Insufficient clock observation")
    gaps = {"clock": _count(clock["sequence_gaps"], "clock gaps")}
    if set(station["sensors"]) != set(SENSORS):
        raise ValueError("Missing or unexpected sensor streams")
    for sensor in SENSORS:
        record = station["sensors"][sensor]
        _count(record["packets"], f"{sensor} packets", minimum=2)
        gaps[sensor] = _count(record["discontinuities"], f"{sensor} discontinuities")
    if not isinstance(station["decode_errors"], list):
        raise ValueError("Invalid decode error record")
    if type(station["manual_disarmed"]) is not bool or type(station["end_armed"]) is not bool:
        raise ValueError("Missing disarm evidence")
    _count(dynamic["samples"], "control samples", minimum=2)
    changes = _count(dynamic["pwm_changes"], "PWM changes")
    neutral = dynamic["neutral_pwm"]
    if not isinstance(neutral, list) or len(neutral) != 6 or any(type(x) is not int for x in neutral):
        raise ValueError("Missing neutral PWM evidence")
    lo, hi = np.searchsorted(raw[:, 2], (begin, begin + duration))
    costs = raw[lo:hi, 2] - raw[lo:hi, 1]
    over = costs > timing["dt_s"]
    indices = np.arange(lo, hi)
    total_over = int(np.sum(over))
    groups = []
    for remainder in range(5):
        selected = indices % 5 == remainder
        count = int(np.sum(selected))
        if not count:
            raise ValueError("Insufficient samples for modulo-five groups")
        group_over = int(np.sum(over[selected]))
        groups.append(dict(index_modulo_5=remainder, samples=count, over_budget=group_over,
                           over_budget_pct=100. * group_over / count,
                           share_of_all_overruns_pct=100. * group_over / total_over if total_over else 0.))
    quality = dict(clock_and_sensor_gaps=gaps, no_decode_errors=not station["decode_errors"],
                   clock_messages=clock["clock_messages"],
                   sensor_packets={s: station["sensors"][s]["packets"] for s in SENSORS},
                   pwm_changes=changes, neutral_pwm=neutral,
                   disarmed=station["manual_disarmed"] and not station["end_armed"])
    quality["passed"] = (not any(gaps.values()) and quality["no_decode_errors"] and changes > 0
                         and neutral == [1500] * 6 and quality["disarmed"])
    over_pct = 100. * timing["compute_over_budget"] / timing["completed"]
    log_path = directory / "station.log"
    log = log_path.read_text(errors="replace") if log_path.is_file() else ""
    profile = re.search(r"^\[profile\] using '([^']+)'", log, re.M)
    stage = re.search(r"^\[zenoh\] staged_observations=([01])$", log, re.M)
    return dict(directory=str(directory), revision=revision, engine=station["engine"],
                profile=profile[1] if profile else None, staged=stage[1] == "1" if stage else None,
                device=station["device"], cuda_graph=station["cuda_graph"], duration_s=duration,
                completed=timing["completed"], hz=timing["hz"], rtf=timing["rtf"],
                compute_ms=timing["compute_ms"], max_compute_ms=timing["max_compute_ms"],
                over_budget_pct=over_pct, late_finish_pct=100. * timing["late_finishes"] / timing["completed"],
                max_lateness_ms=timing["max_lateness_ms"],
                deadline_pass=timing["compute_ms"]["p99"] <= .5 and over_pct < 1.,
                quality=quality, modulo_five=groups,
                modulo_note="Absolute trace indices only; no physical control phase is inferred.")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directories", nargs="+", type=Path)
    args = parser.parse_args()
    try:
        print(json.dumps([trial(path) for path in args.directories], indent=2, allow_nan=False))
    except (OSError, ValueError, KeyError, TypeError) as error:
        parser.exit(2, f"Invalid station evidence: {error}\n")


if __name__ == "__main__":
    main()
