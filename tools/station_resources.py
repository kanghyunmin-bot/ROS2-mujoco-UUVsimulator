"""Linux station process-tree sampling, independent of the physics loop."""
import argparse
import json
import os
from pathlib import Path
import time

from tools.compare_platforms import gpu_memory, rss_mib


def tree(root):
    # A subprocess can be parented by any thread of the station process.
    found, pending = set(), [root]
    while pending:
        pid = pending.pop()
        if pid in found:
            continue
        found.add(pid)
        for path in Path(f"/proc/{pid}/task").glob("*/children"):
            try:
                pending.extend(map(int, path.read_text().split()))
            except (OSError, ValueError):
                continue
    return found


def cpu_times(pids):
    result = {}
    for pid in pids:
        try:
            stat = Path(f"/proc/{pid}/stat").read_text().rsplit(")", 1)[1].split()
            result[(pid, stat[19])] = (int(stat[11]) + int(stat[12])) / os.sysconf("SC_CLK_TCK")
        except (OSError, IndexError, ValueError):
            continue
    return result


def cpu_percent(before, after, elapsed):
    """Count only processes observed at both ends. One logical CPU is 100%."""
    return 100 * sum(after[k] - before[k] for k in before.keys() & after.keys()) / elapsed


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("pid", type=int)
    args = p.parse_args()
    before, previous, index = {}, None, 0
    while Path(f"/proc/{args.pid}").exists():
        pids = tree(args.pid)
        now, current = time.monotonic(), cpu_times(pids)
        peak, error = gpu_memory(pids) if index % 5 == 0 else (None, None)
        print(json.dumps(dict(monotonic_s=now, pids=sorted(pids), rss_mib=rss_mib(pids),
            cpu_pct=None if previous is None else cpu_percent(before, current, now-previous),
            compute_vram_mib=peak, gpu_error=error), allow_nan=False), flush=True)
        before, previous = current, now
        index += 1
        time.sleep(1.)


if __name__ == "__main__":
    main()
