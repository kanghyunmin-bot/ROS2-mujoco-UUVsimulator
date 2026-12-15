"""Select and execute local checks with bounded process lifetimes."""
from __future__ import annotations

import json
import os
from pathlib import Path
import re
import shutil
import signal
import subprocess
import sys
import tempfile
import time

from impact import inspect_files, plan
from workspace import LOCAL, PYTHON, ROOT, TEMPLATES, git, now, save

AUTOMATION = "scripts/automation"
SAFE_ENV = {"PYTHONDONTWRITEBYTECODE": "1", "OMP_NUM_THREADS": "1", "MKL_NUM_THREADS": "1",
            "OPENBLAS_NUM_THREADS": "1", "PYTEST_DISABLE_PLUGIN_AUTOLOAD": "1"}


def metadata(root):
    """Validate the repository contract without requiring a Codex account."""
    instructions = (root / "AGENTS.md").read_text()
    if ".agents/skills/" not in instructions or "make agent-status" not in instructions:
        raise ValueError("AGENTS.md must route work through the repository skills and state")
    descriptions = set()
    paths = list((root / ".agents/skills").glob("*/SKILL.md"))
    if not paths:
        raise ValueError("No repository skills found")
    for path in paths:
        data = path.read_text()
        fields = data.split("---\n", 2)
        if len(fields) < 3 or fields[0] or not fields[2].strip():
            raise ValueError(f"Missing skill front matter or workflow in {path}")
        desc = re.search(r"^description: (.+)$", fields[1], re.M)
        if (not re.fullmatch("[a-z0-9-]{1,64}", path.parent.name)
                or f"name: {path.parent.name}" not in fields[1].splitlines() or not desc
                or desc[1] in descriptions or not desc[1].strip()):
            raise ValueError(f"Invalid or duplicate skill metadata in {path}")
        descriptions.add(desc[1])
    for path in [*TEMPLATES.values(), Path("context/project/status.md")]:
        if not (root / path).read_text().strip():
            raise ValueError(f"Empty {path}")
    for script in ("hooks/dispatch.py", f"{AUTOMATION}/agent.py", f"{AUTOMATION}/measure.py"):
        if not os.access(root / script, os.X_OK):
            raise ValueError(f"Missing executable bit on {script}")
    print(f"Verified {len(descriptions)} repository skills and {len(TEMPLATES)} templates.")


def clean_env():
    env = {k: v for k, v in os.environ.items() if not k.startswith("GIT_")
           and k not in ("MAKEFLAGS", "MFLAGS", "MAKEOVERRIDES", "MAKELEVEL", "PYTHONPATH",
                         "PYTEST_ADDOPTS", "PYTHONHOME", "ARGS", "BASE", "FILES", "KIND")}
    env.update(SAFE_ENV)
    return env


class Checks:
    def __init__(self, action, state, dry=False):
        self.action = action
        self.dry = dry
        self.record = dict(action=action, time=now(), revision=state, commands=[], skipped=[], paths=[])

    def run(self, *argv, root=ROOT, env=None, timeout=180):
        argv = list(map(str, argv))
        print("+", " ".join(argv), flush=True)
        cmd = {"argv": argv}
        self.record["commands"].append(cmd)
        if self.dry:
            return
        timeout = int(os.getenv("AGENT_TIMEOUT", timeout))
        if not 1 <= timeout <= 86400:
            raise ValueError("AGENT_TIMEOUT must be 1 to 86400 seconds")
        start = time.monotonic()
        with tempfile.TemporaryFile() as log:
            proc = subprocess.Popen(argv, cwd=root, env=clean_env() | (env or {}), stdin=subprocess.DEVNULL,
                                    stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
            try:
                code = proc.wait(timeout=timeout)
            except BaseException:
                if proc.poll() is None:
                    os.killpg(proc.pid, signal.SIGTERM)
                    try:
                        proc.wait(4)
                    except subprocess.TimeoutExpired:
                        os.killpg(proc.pid, signal.SIGKILL)
                        proc.wait()
                raise
            finally:
                cmd.update(seconds=round(time.monotonic() - start, 4), returncode=proc.returncode)
            log.seek(max(0, log.tell() - 16384))
            text = log.read().decode(errors="replace")
        # Persist command outcomes and counters, never arbitrary subprocess logs or environment values.
        summary = re.findall(r"^\d+ passed[^\n]*|^Ran \d+ tests?[^\n]*", text, flags=re.M)
        if summary:
            cmd["summary"] = summary[-1]
            print(summary[-1])
        elif not code:
            print("\n".join(text.splitlines()[-2:])[:550])
        if code:
            # Keep allowlisted test identities and error classes, never arbitrary log lines.
            patterns = (r"(?m)^(?:FAILED|ERROR) [\w./-]+(?:::[\w.]+)*",
                        r"(?m)^(?:FAIL|ERROR): [\w.]+", r"(?m)^\w+(?:Error|Exception):",
                        r'File "[\w./-]+\.py", line \d+',
                        r'(?m)^[\w./-]+\.py:\d+: [\w.]+Error')
            cmd["diagnostics"] = list(dict.fromkeys(x for pat in patterns for x in re.findall(pat, text)))[:16]
            print("See .agent-local/results/" + self.action + ".json", file=sys.stderr)
            if self.action != "watch-check":
                print("\n".join(text.splitlines()[-24:]), file=sys.stderr)
            raise RuntimeError(f"{argv[0]} exited {code}. Correct the failure and rerun make agent-check.")

    def skip(self, reason):
        print("SKIP", reason)
        self.record["skipped"].append(reason)

    def make(self, root, target, *args):
        self.run("make", "--no-print-directory", target, f"SIM_ENV={PYTHON.parent.parent}",
                 f"PYTHON={PYTHON}", f"DOC_ENV={ROOT / '.venv-docs'}", *args, root=root, timeout=900)

    def selftest(self, root, quick=False):
        metadata(root)
        self.run(PYTHON if PYTHON.exists() else sys.executable, "-m", "unittest", "discover",
                 "-s", AUTOMATION, "-p", "test_*.py", root=root,
                 env={"UUV_AGENT_NESTED": "1"} if quick else {}, timeout=180)

    def build(self, root):
        self.run(sys.executable, "-m", "compileall", "-q", "uuv_mujoco", "tools", AUTOMATION,
                 "-x", r"/(generated|logs|__pycache__)/", root=root,
                 env={"PYTHONPYCACHEPREFIX": str(LOCAL / "build")})

    def smoke(self, root, integration=False):
        device = os.getenv("DEVICE", "cpu")
        if device not in ("cpu", "cuda"):
            raise ValueError("Choose DEVICE=cpu or DEVICE=cuda")
        args = "--engine newton-mujoco --profile bluerov2_cad --steps "
        args += "2000 --unpaced --zenoh" if integration else "20 --unpaced"
        self.make(root, "headless", f"DEVICE={device}", "ARGS=" + args)

    def environment(self, root):
        self.run(PYTHON, "-m", "pip", "check", root=root)
        self.run(PYTHON, "-c", "import mujoco,newton,warp,numpy; print('MuJoCo',mujoco.__version__,"
                 "'Newton',newton.__version__,'Warp',warp.__version__,'NumPy',numpy.__version__)", root=root)

    def measure(self, root=ROOT, profile=False):
        args = ["--profile"] if profile else []
        self.run(PYTHON, f"{AUTOMATION}/measure.py", *args, root=root, timeout=1800,
                 env={"UUV_EVIDENCE_DIR": str(LOCAL / "benchmarks")})

    def selected(self, paths, *, root=ROOT, quick=False, base="HEAD", publish=False, tests_only=False):
        scope = plan(paths, quick=quick)
        self.record.update(paths=paths, **scope)
        actions = set(scope["actions"])
        if tests_only:
            actions &= {"selftest", "full"}
        print("Impact", json.dumps(scope), flush=True)
        if not paths:
            print("No changed paths. Use FILES or BASE for an explicit selection.")
        errors = inspect_files(root, paths)
        if errors:
            raise ValueError("\n".join(errors[:30]))
        for name in paths:
            f = root / name
            if not f.is_file() or f.is_symlink():
                continue
            if f.suffix in (".sh", ".bash"):
                self.run("bash", "-n", f, root=root)
            if f.suffix in (".yml", ".yaml"):
                self.run(PYTHON, "-c", "import yaml,sys; yaml.safe_load(open(sys.argv[1]))", f, root=root)
            if f.suffix == ".js" and shutil.which("node"):
                self.run("node", "--check", f, root=root)
        if "selftest" in actions or not paths:
            self.selftest(root, quick)
        if "environment" in actions:
            self.environment(root)
        if "build" in actions or publish:
            self.build(root)
        selected = [test for test in scope["tests"] if (root / test.split("::")[0]).is_file()]
        if "full" in actions or publish:
            self.make(root, "test")
        elif selected:
            env = {"CUDA_VISIBLE_DEVICES": "", "UUV_DFKI_BAGS": ""} if quick else {}
            self.run(PYTHON, "-m", "pytest", "-q", "--disable-warnings", "--", *selected, root=root, env=env)
        elif tests_only and "selftest" not in actions:
            print("No paired test file. Static checks completed.")
        if "gui" in actions:
            self.run(PYTHON, "-m", "pytest", "-q", "tests/test_station_device.py",
                     "tests/test_station_dynamic.py", root=root)
            self.skip("Interactive WebGL and visual control review require a running local Viser station.")
        if "integration" in actions:
            self.smoke(root, True)
        if "jazzy" in actions:
            if Path("/opt/ros/jazzy/setup.bash").is_file() and (root / "ros2/env.bash").is_file():
                self.make(root, "test-jazzy")
            else:
                self.skip("ROS 2 Jazzy is unavailable.")
        if "docs" in actions or publish:
            self.make(root, "docs-check", f"BASE={base}")
        if "cuda" in actions and os.getenv("DEVICE", "cpu") != "cuda":
            self.skip("CUDA benchmark is a separate DEVICE=cuda run. Device tests use available hardware.")
        if "benchmark" in actions:
            self.measure(root)
        if set(scope["modules"]) & {"physics", "geometry", "station", "communication", "environment", "calibration", "configuration"}:
            self.record["context_review"] = sorted(set(scope["context"]) | {"context/project/status.md"})
            print("Review for changed assumptions:", ", ".join(self.record["context_review"]))

    def finish(self, status, message=""):
        if self.dry:
            return
        self.record.update(status=status, finished=now(), message=message)
        save(LOCAL / "results" / (self.action + ".json"), self.record)
        save(LOCAL / "latest.json", self.record)
