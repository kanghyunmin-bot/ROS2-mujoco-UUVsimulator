"""Inspect a paced run without hiding late work behind wall-clock rebases."""
import argparse
import json
from pathlib import Path

import numpy as np

from uuv_mujoco.sim.scheduling.trace import FIELDS, HEADER, MAGIC, ROW


def summarize(path, warmup=0., seconds=None):
    """Measure full-run drift and isolate work exceeding the plant period."""
    path = Path(path)
    with path.open("rb") as f:
        header = f.read(HEADER.size)
    size = path.stat().st_size - HEADER.size
    if size <= 0 or size % ROW.size:
        raise ValueError("Empty or truncated schedule trace")
    magic, dt = HEADER.unpack(header)
    if magic != MAGIC or not np.isfinite(dt) or dt <= 0:
        raise ValueError("Invalid schedule header")
    dtype = np.dtype([(k, "<u8" if i < 2 else "<f8") for i, k in enumerate(FIELDS)])
    data = np.memmap(path, dtype=dtype, offset=HEADER.size, mode="r")
    ideal, ready, start, end = (data[k] for k in FIELDS[2:6])
    if (not np.array_equal(data["tick"], np.arange(len(data)))
            or any(not np.isfinite(data[k]).all() for k in FIELDS[2:])
            or np.any(data["mask"] > 31) or any(np.any(data[k] < 0) for k in FIELDS[6:])
            or np.any(np.abs(ideal - (ready[0] + data["tick"] * dt)) > 1.e-8)
            or np.any(np.diff(ready) <= 0) or np.any(start[1:] < end[:-1])
            or np.any(start > end)):
        raise ValueError("Invalid or missing schedule records")
    if not np.isfinite(warmup) or warmup < 0:
        raise ValueError("Invalid warmup")
    begin = start[0] + warmup
    if seconds is None:
        hi = len(data)
    else:
        if not np.isfinite(seconds) or seconds <= 0 or begin + seconds > end[-1]:
            raise ValueError("Invalid or incomplete interval")
        hi = int(np.searchsorted(end, begin + seconds))
    lo = int(np.searchsorted(end, begin))
    if lo >= hi:
        raise ValueError("No complete steps in interval")
    sel = slice(lo, hi)
    cost = end[sel] - start[sel]
    lag = end[sel] - ideal[sel] - dt
    over = cost > dt
    # Residual delay also includes loop and tracing overhead. A user-space
    # trace cannot isolate kernel scheduling latency.
    available = ready[sel].copy()
    if lo:
        np.maximum(available, end[lo-1:hi-1], out=available)
    else:
        np.maximum(available[1:], end[:hi-1], out=available[1:])
    residual = np.maximum(0., start[sel] - available)
    jobs = {}
    for bit, name in enumerate(("fcu", "general", "motor", "a50", "ping")):
        due = (data["mask"][sel] & (1 << bit)) != 0
        jobs[name] = dict(ticks=int(due.sum()), over=int((due & over).sum()))
    phases = {}
    for field in FIELDS[6:]:
        values = data[field][sel]
        active = values[values > 0]
        if len(active):
            phases[field] = dict(n=len(active), p50_p99_us=(np.percentile(active, [50, 99]) * 1e6).tolist())
    return dict(ticks=len(cost), over=int(over.sum()), late=int((lag > 0).sum()),
                inherited=int((end[max(0, lo-1):hi-1] > ready[max(1, lo):hi]).sum()),
                rebased=int((np.abs(np.diff(ready[max(0, lo-1):hi]) - dt) > 1.e-8).sum()),
                residual_start_p50_p99_us=(np.percentile(residual, [50, 99]) * 1e6).tolist(),
                worst_lag_ms=float(max(0., lag.max()) * 1000), jobs=jobs, phases=phases)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("trace", type=Path)
    parser.add_argument("--warmup", type=float, default=0.)
    parser.add_argument("--seconds", type=float)
    args = parser.parse_args()
    print(json.dumps(summarize(args.trace, args.warmup, args.seconds), indent=2, allow_nan=False))
