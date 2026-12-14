"""Run offline CFD cases with bounded ranks and a benchmark pause file."""
import argparse
import json
import os
from pathlib import Path
import signal
import subprocess
import time


def descendants(pid):
    """Return only descendants of the solver launched by this runner."""
    found = [pid]
    for parent in found:
        try:
            children = Path(f"/proc/{parent}/task/{parent}/children").read_text()
        except FileNotFoundError:
            continue
        found.extend(int(child) for child in children.split())
    return found


def run(command, log, pause):
    while pause.exists():
        time.sleep(.25)
    with log.open("w") as output:
        process = subprocess.Popen(command, stdout=output, stderr=subprocess.STDOUT,
                                   start_new_session=True)
        paused = []
        while process.poll() is None:
            if pause.exists() and not paused:
                paused = descendants(process.pid)
                for pid in reversed(paused):
                    try:
                        os.kill(pid, signal.SIGSTOP)
                    except ProcessLookupError:
                        pass
                print(f"Paused {log.parent}", flush=True)
            elif not pause.exists() and paused:
                for pid in paused:
                    try:
                        os.kill(pid, signal.SIGCONT)
                    except ProcessLookupError:
                        pass
                paused = []
                print(f"Resumed {log.parent}", flush=True)
            time.sleep(.25)
    if process.returncode:
        raise RuntimeError(f"{command[0]} failed ({process.returncode}); see {log}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("cases", nargs="+", type=Path)
    parser.add_argument("--pause-file", required=True, type=Path)
    parser.add_argument("--ranks", type=int, choices=[1, 2, 4], default=4)
    args = parser.parse_args()
    for case in args.cases:
        if (case/"run.log").exists():
            raise FileExistsError(f"Preserving existing run: {case}")
        run(["checkMesh", "-allTopology", "-allGeometry", "-case", str(case)], case/"check.log", args.pause_file)
        if "Mesh OK." not in (case/"check.log").read_text():
            raise RuntimeError(f"Mesh quality failed: {case}")
        if args.ranks > 1:
            (case/"system/decomposeParDict").write_text(
                "FoamFile {version 2.0; format ascii; class dictionary; object decomposeParDict;}\n"
                f"numberOfSubdomains {args.ranks};\nmethod simple;\nsimpleCoeffs {{ n ({args.ranks} 1 1); delta 0.001; }}\n")
            run(["decomposePar", "-case", str(case)], case/"decompose.log", args.pause_file)
            command = ["mpirun", "-np", str(args.ranks), "simpleFoam", "-parallel", "-case", str(case)]
        else:
            command = ["simpleFoam", "-case", str(case)]
        start = time.monotonic()
        run(command, case/"run.log", args.pause_file)
        (case/"execution.json").write_text(json.dumps({
            "command": command, "elapsed_wall_s": time.monotonic()-start,
            "ranks": args.ranks, "pause_file": str(args.pause_file)}, indent=2)+"\n")
        print(f"Completed {case}", flush=True)


if __name__ == "__main__":
    main()
