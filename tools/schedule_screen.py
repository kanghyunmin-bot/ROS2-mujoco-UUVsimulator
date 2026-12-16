"""Screen matching BlueROV2 CPU and CUDA traces before a longer repeat."""
import argparse
import json
from pathlib import Path
import re

import numpy as np

from tools.blue_sustained import audit
from tools.blue_tick_report import trial
from tools.step_report import summarize


def inspect(folder):
    """Recheck functional evidence and the original, unrephased tick deadlines."""
    folder = Path(folder)
    app = (folder / "audit.json").is_file()
    log = (folder / ("sim.log" if app else "station.log")).read_text(errors="replace")
    if ("[profile] using 'bluerov2_cad'" not in log
            or "[zenoh] staged_observations=0" not in log):
        raise ValueError("Expected Standard CAD with unstaged Zenoh sensors")
    device = re.search(r"^\[physics\] engine=newton-mujoco .*device=(cpu|cuda)$", log, re.M)
    if not device:
        raise ValueError("Expected a Newton MuJoCo device")
    schedule = re.search(r"^\[schedule\] (\w+) ticks=20$", log, re.M)
    if app:
        saved = json.loads((folder / "audit.json").read_text())
        check = audit(folder, saved["window_s"], saved["warmup_s"])
        passed = all(check["integrity"].values())
        timing = check["timing"]
    else:
        station = trial(folder)
        if station["device"] != device[1]:
            raise ValueError("Device disagrees with the station log")
        passed = station["quality"]["passed"]
        timing = json.loads((folder / "timing.json").read_text())
    path = folder / "steps.bin"
    seconds = timing["wall_s"]
    timing = summarize(path, timing["warmup_s"], seconds)
    if path.stat().st_size % 32 or timing["dt_s"] != .0005 or seconds < 60:
        raise ValueError("Expected complete 2 kHz records over at least 60 seconds")
    raw = np.memmap(path, dtype="=f8", mode="r").reshape(-1, 4)
    begin = raw[0, 1] + timing["warmup_s"]
    lo, hi = np.searchsorted(raw[:, 2], [begin, begin + seconds])
    deadlines = raw[0, 0] + (np.arange(lo, hi) + 1) * timing["dt_s"]
    late = 100 * float(np.mean(raw[lo:hi, 2] > deadlines))
    over = 100 * timing["compute_over_budget"] / timing["completed"]
    return dict(workload="humble" if app else "station", device=device[1],
                base=(folder / "revision.txt").read_text().strip(), seconds=seconds,
                schedule=schedule[1] if schedule else "legacy", functional=passed,
                hz=timing["hz"], rtf=timing["rtf"], over_pct=over,
                p99_ms=timing["compute_ms"]["p99"], original_late_pct=late)


def screen(records):
    """Nominate a repeat only. Operators still verify identical builds and delivery age."""
    if not records or len({(r["base"], r["schedule"], r["workload"], r["seconds"])
                           for r in records}) != 1:
        raise ValueError("Require matched revision, schedule, workload and duration")
    candidates = []
    devices = {r["device"] for r in records}
    if devices != {"cpu", "cuda"}:
        return dict(status="unverified", repeat=None, records=records)
    for device in sorted(devices):
        runs = [r for r in records if r["device"] == device]
        if all(r["functional"] and r["hz"] >= 2000 and .99 <= r["rtf"] <= 1.01
               and r["p99_ms"] <= .5 and r["over_pct"] < 1 and r["original_late_pct"] < 1
               for r in runs):
            candidates.append((max(r["p99_ms"] for r in runs), device))
    return dict(status="repeat" if candidates else "no_candidate",
                repeat=min(candidates)[1] if candidates else None, records=records)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folders", nargs="+", type=Path)
    args = parser.parse_args()
    print(json.dumps(screen([inspect(folder) for folder in args.folders]), allow_nan=False, indent=2))
