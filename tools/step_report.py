"""Measure paced headless physics throughput and individual completion deadlines."""

import argparse
import json
import math
from pathlib import Path

import numpy as np


def summarize(path, warmup_s=5., duration_s=600.):
    """Use a fixed wall interval after warmup, excluding incomplete I/O blocks."""
    if not (math.isfinite(warmup_s) and warmup_s >= 0 and math.isfinite(duration_s) and duration_s > 0):
        raise ValueError("Invalid wall interval")
    rows = path.stat().st_size // (4 * 8)
    if rows < 2:
        raise ValueError("Empty trace")
    scheduled, started, finished, dt = np.memmap(path, mode="r", dtype="=f8", shape=(rows, 4)).T
    begin = started[0] + warmup_s
    end = begin + duration_s
    if finished[-1] < end:
        raise ValueError(f"Need {end - finished[-1]:.3f} more seconds of trace")
    if not (np.isfinite(scheduled).all() and np.isfinite(started).all() and np.isfinite(finished).all()
            and np.isfinite(dt[0]) and dt[0] > 0 and (dt == dt[0]).all()
            and (finished >= started).all() and (np.diff(scheduled) > 0).all()
            and (started[1:] >= finished[:-1]).all()):
        raise ValueError("Invalid timestamp, timestep or ordering")
    lo, hi = np.searchsorted(finished, (begin, end))
    if hi <= lo:
        raise ValueError("No completed steps in interval")
    sel = slice(lo, hi)
    cost = finished[sel] - started[sel]
    lateness = finished[sel] - scheduled[sel] - dt[0]
    boundaries = begin + np.arange(1 + int(duration_s // 5)) * 5.
    rates = np.diff(np.searchsorted(finished, boundaries)) / 5.
    pct = np.percentile(cost, [50, 95, 99, 99.9]) * 1e3
    return dict(warmup_s=warmup_s, wall_s=duration_s, dt_s=float(dt[0]), completed=int(hi-lo),
                sim_s=float((hi-lo)*dt[0]), hz=float((hi-lo)/duration_s),
                rtf=float((hi-lo)*dt[0]/duration_s),
                compute_ms=dict(zip(("p50","p95","p99","p99_9"), pct.tolist())),
                max_compute_ms=float(cost.max()*1e3),
                compute_over_budget=int(np.sum(cost > dt[0])),
                late_finishes=int(np.sum(lateness > 0)),
                max_lateness_ms=float(max(0., lateness.max())*1e3),
                full_5s_hz=rates.tolist())


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("trace", type=Path)
    parser.add_argument("--warmup", type=float, default=5.)
    parser.add_argument("--seconds", type=float, default=600.)
    opt = parser.parse_args()
    print(json.dumps(summarize(opt.trace, opt.warmup, opt.seconds), indent=2, allow_nan=False))
