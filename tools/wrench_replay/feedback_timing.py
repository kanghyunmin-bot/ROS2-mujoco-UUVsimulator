"""Optional process-local completion intervals for reduced Linux feedback replay."""
import os
from pathlib import Path
import time


def begin():
    return [] if os.environ.get("UUV_FEEDBACK_TIMING") == "1" else None


def mark(rows):
    if rows is not None:
        rows.append((time.monotonic_ns(), time.process_time_ns()))


def finish(rows, target, entry):
    if rows is None:
        return
    import resource

    with target.with_suffix(".timing.csv").open("x") as file:
        print(entry, resource.getrusage(resource.RUSAGE_SELF).ru_maxrss, os.getpid(), sep=",", file=file)
        for wall, cpu in rows:
            print(wall, cpu, sep=",", file=file)


def summarize(path, count, dt, warmup=200):
    import numpy as np

    with Path(path).open() as file:
        entry, rss, pid = map(int, file.readline().split(","))
        data = np.loadtxt(file, delimiter=",", dtype=np.int64, ndmin=2)
    increments = np.diff(data, axis=0)
    if (data.shape != (count + 1, 2) or not 0 <= warmup < count or not 0 < dt < float("inf")
            or data[0, 0] < entry or np.any(increments[:, 0] <= 0) or np.any(increments[:, 1] < 0)):
        raise ValueError("Invalid timing samples")
    wall, cpu = data[-1] - data[warmup]
    p50, p95, p99 = np.percentile(increments[warmup:, 0] / 1000., [50, 95, 99])
    return dict(steps=count-warmup, warmup=warmup, process_id=pid, rss_peak_mib=rss/1024.,
                setup_s=(data[0, 0]-entry)*1.e-9, start_ns=int(data[warmup, 0]), end_ns=int(data[-1, 0]),
                wall_s=wall*1.e-9, cpu_pct=100.*cpu/wall, p50_us=p50, p95_us=p95, p99_us=p99,
                rtf=dt*(count-warmup)/(wall*1.e-9))


def aggregate(baseline, trials, monitor):
    """Require an identical manifest and byte-identical state traces before reporting timings."""
    import hashlib
    import json

    reference = json.loads((baseline / "results.json").read_text())
    inputs = reference["input"]
    inputs.pop("timestamp_utc")
    engines = ("native", "stonefish", "gazebo", "isaac")
    files = ["loads.txt", "motors.csv", *(f"{e}.txt" for e in engines)]
    digests = {f: hashlib.sha256((baseline / f).read_bytes()).hexdigest() for f in files}
    if len(set(d.resolve() for d in [baseline, *trials])) != 1 + len(trials) or len(trials) < 3:
        raise ValueError("Use one baseline and at least three distinct repetitions")
    samples = [row.split() for row in monitor.read_text().splitlines()] if monitor else []
    runs = []
    for trial in trials:
        result = json.loads((trial / "results.json").read_text())
        result["input"].pop("timestamp_utc")
        if result["input"] != inputs or any(
            hashlib.sha256((trial / f).read_bytes()).hexdigest() != digests[f] for f in files
        ):
            raise ValueError(f"Replay differs from baseline in {trial.name}")
        row = {}
        for engine in engines:
            stat = summarize(trial / f"{engine}.timing.csv", inputs["steps"], inputs["dt_s"])
            pid = stat.pop("process_id")
            stat.pop("start_ns")
            stat.pop("end_ns")
            if engine == "isaac":
                # pmon includes initialization and shutdown and can miss the whole score window.
                matches = [s for s in samples if len(s) >= 12 and s[3] == str(pid)]
                for index, key in ((5, "sm_pct"), (11, "fb_mib")):
                    values = [int(s[index]) for s in matches if s[index].isdigit()]
                    stat["sampled_process_max_" + key] = max(values, default=None)
            row[engine] = stat
        runs.append(row)
    return dict(inputs=inputs, sha256=digests, rmse=reference["rmse_against_native_proxy"],
                runs=runs, comparable_full_platforms=False)


if __name__ == "__main__":
    import argparse
    import json

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("baseline", type=Path)
    parser.add_argument("trials", type=Path, nargs="+")
    parser.add_argument("--pmon", type=Path, help="nvidia-smi pmon -s um -d 1 -o DT for these runs")
    args = parser.parse_args()
    print(json.dumps(aggregate(args.baseline, args.trials, args.pmon), indent=2, allow_nan=False))
