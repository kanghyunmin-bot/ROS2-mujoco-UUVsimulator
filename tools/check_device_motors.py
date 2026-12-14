"""Run CPU-Warp and CUDA T200 numerical checks without benchmarking."""
from __future__ import annotations

import argparse
from datetime import datetime, timezone
import hashlib
from importlib.metadata import version
import json
from pathlib import Path
import subprocess
import sys

import warp as wp

ROOT = Path(__file__).resolve().parents[1]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path, help="New evidence directory")
    parser.add_argument("--acceptance", type=Path,
                        default=ROOT / "docx/validation/ut27-data/numeric-gates.json")
    args = parser.parse_args()
    acceptance = args.acceptance.read_bytes()
    args.output.mkdir(parents=True, exist_ok=False)
    command = [sys.executable, "-m", "pytest", "-q", "tests/test_warp_t200.py"]
    run = subprocess.run(command, cwd=ROOT, text=True, capture_output=True, check=False)
    (args.output / "pytest.stdout.log").write_text(run.stdout)
    (args.output / "pytest.stderr.log").write_text(run.stderr)
    git = lambda *params: subprocess.check_output(["git", "-C", str(ROOT), *params], text=True).strip()
    wp.init()
    cuda = bool(wp.is_cuda_available())
    info = dict(created_utc=datetime.now(timezone.utc).isoformat(), git_commit=git("rev-parse", "HEAD"),
                working_tree=git("status", "--short"), command=command, returncode=run.returncode,
                cuda_available=cuda, cuda_device=str(wp.get_device("cuda:0")) if cuda else None,
                versions={name: version(name) for name in ("mujoco", "newton", "warp-lang", "numpy")},
                acceptance_path=str(args.acceptance.resolve()), acceptance_sha256=hashlib.sha256(acceptance).hexdigest(),
                tested_scope="Device T200 only. Flat surface and uniform per-world current; no SITL, sensors or solver integration.",
                note="Numerical agreement with CPU implementation is not physical validation or a timing result.")
    (args.output / "result.json").write_text(json.dumps(info, indent=2, allow_nan=False) + "\n")
    print(run.stdout, end="")
    if not cuda:
        print("CUDA unavailable: device tests were skipped", file=sys.stderr)
    if run.returncode:
        raise SystemExit(run.returncode)


if __name__ == "__main__":
    main()
