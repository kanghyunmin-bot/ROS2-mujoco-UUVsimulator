"""Run a finite, local-only BlueROV2 VECTORED motion test."""
import argparse
from pathlib import Path
import time

from uuv_mujoco.physics.engines import DEFAULT_ENGINE, ENGINES
from uuv_mujoco.pilot import MOVES, Options, bench


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--engine", choices=ENGINES, default=DEFAULT_ENGINE)
    parser.add_argument("--report", type=Path)
    args = parser.parse_args()
    output = args.report or Path(f"logs/motion-{args.engine}.json")
    start = time.monotonic()
    with bench(Options(engine=args.engine, report=output)) as pilot:
        started = False
        while not pilot.done:
            if time.monotonic()-start > 90:
                raise TimeoutError("No complete run within 90 s")
            pilot.tick()
            if pilot.phase == "Ready" and not started:
                pilot.events.put("Test all")
                started = True
            time.sleep(.01)
        if len(pilot.results) != len(MOVES) or not all(m["passed"] for m in pilot.results):
            raise SystemExit("Incomplete or failed motion test")
        print("Passed all directions:", output, flush=True)


if __name__ == "__main__":
    main()
