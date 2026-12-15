"""Observe actual events in an isolated local repository with no network remote."""
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import time
import unittest

from workspace import ROOT
from validation import clean_env


@unittest.skipIf(os.getenv("UUV_AGENT_NESTED") == "1", "Omit event simulation in a quick hook")
class Workflow(unittest.TestCase):
    def command(self, *args, ok=True, env=None):
        run = subprocess.run(args, cwd=self.repo, env=self.env | (env or {}), capture_output=True,
                             text=True, timeout=65)
        self.assertEqual(run.returncode == 0, ok, (args, run.stdout[-900:], run.stderr[-900:]))
        return run.stdout + run.stderr

    def agent(self, *args, **kwargs):
        return self.command(sys.executable, "scripts/automation/agent.py", *args, **kwargs)

    def setUp(self):
        temp = tempfile.TemporaryDirectory(prefix="uuv-lifecycle-")
        self.addCleanup(temp.cleanup)
        self.repo = Path(temp.name) / "repo"
        self.remote = Path(temp.name) / "origin.git"
        self.repo.mkdir()
        self.env = clean_env() | {"GIT_CONFIG_GLOBAL": os.devnull, "GIT_CONFIG_NOSYSTEM": "1",
                                  "GIT_TERMINAL_PROMPT": "0", "UUV_AGENT_NESTED": "1"}
        for key in ("MODE", "DRY_RUN", "AGENT_TIMEOUT", "DEVICE", "SCENARIO", "BASELINE"):
            self.env.pop(key, None)
        self.command("git", "init", "-q", "-b", "demo")
        self.command("git", "config", "user.name", "Local test")
        self.command("git", "config", "user.email", "fixture@example.invalid")
        self.command("git", "init", "-q", "--bare", str(self.remote))
        self.command("git", "remote", "add", "local", str(self.remote))
        for folder in ("scripts/automation", "hooks", ".agents/skills", "templates", "context",
                       ".github/ISSUE_TEMPLATE"):
            shutil.copytree(ROOT / folder, self.repo / folder, ignore=shutil.ignore_patterns("__pycache__"))
        for name in ("AGENTS.md", ".github/PULL_REQUEST_TEMPLATE.md", ".gitignore"):
            shutil.copy2(ROOT / name, self.repo / name)
        # Keep this fixture independent of simulation and documentation installations.
        (self.repo / "Makefile").write_text("test:\n\tpython3 -m py_compile sample.py\n"
                                           "docs-check:\n\ttest -s AGENTS.md\n")
        for name in ("uuv_mujoco", "tools"):
            (self.repo / name).mkdir()
            (self.repo / name / "__init__.py").write_text("")
        (self.repo / ".venv/bin").mkdir(parents=True)
        (self.repo / ".venv/bin/python").symlink_to(sys.executable)
        self.sample = self.repo / "sample.py"
        self.sample.write_text("value = 1\n")
        self.command("git", "add", ".")
        self.command("git", "commit", "-qm", "Seed local fixture")
        self.command("git", "push", "-q", "local", "demo")
        self.local = self.repo / ".agent-local"
        self.agent("install")
        self.addCleanup(self.agent, "uninstall")

    def record(self, name):
        return json.loads((self.local / (name + ".json")).read_text())

    def wait_for(self, checks):
        deadline = time.monotonic() + 20
        while time.monotonic() < deadline:
            status = self.record("watch")
            if status["checks"] >= checks:
                return status
            time.sleep(.2)
        self.fail((self.local / "watch.log").read_text()[-400:])

    def test_watch_debounce_failure_recovery_and_removal(self):
        first = self.record("watch")
        self.agent("install")
        self.assertEqual(self.record("watch")["pid"], first["pid"])
        for i in range(4):
            self.sample.write_text(f"bad syntax {i}\n")
            time.sleep(.07)
        self.assertIn("STALE", self.agent("status"))
        result = self.wait_for(1)
        self.assertEqual(result["checks"], 1)
        self.assertNotEqual(result["returncode"], 0)
        self.assertEqual(self.record("results/watch-check")["status"], "failed")
        self.sample.write_text("value = 2\n")
        self.assertEqual(self.wait_for(2)["returncode"], 0)
        self.assertEqual(self.record("results/watch-check")["paths"], ["sample.py"])
        self.assertIn("State current", self.agent("status"))
        self.agent("uninstall")
        self.assertIn("watcher False", self.agent("status"))
        self.agent("install")
        self.assertIn("hooks True", self.agent("status"))

    def test_staged_checks_can_read_the_revision_and_clean_index_snapshot(self):
        self.agent("watch", env={"MODE": "stop"})
        self.sample.write_text("value = 2\n")
        self.command("git", "add", "sample.py")
        self.sample.write_text("value = 3\n")
        self.command(sys.executable, "-c", """
import sys, subprocess
sys.path.insert(0, "scripts/automation")
from agent import precommit
from validation import Checks
from workspace import head, snapshot

def inspect(paths, *, root, quick):
    def git(*args):
        return subprocess.check_output(["git", *args], cwd=root, text=True).strip()
    assert git("rev-parse", "HEAD") == head()
    assert git("diff", "--name-only") == ""
    assert git("diff", "--cached", "--name-only") == "sample.py"
    assert (root / "sample.py").read_text().strip() == "value = 2"

checks = Checks("pre-commit", snapshot())
checks.selected = inspect
precommit(checks)
""")
        self.assertEqual(self.sample.read_text(), "value = 3\n")

    def test_git_uses_index_and_exact_outgoing_objects(self):
        self.agent("watch", env={"MODE": "stop"})
        self.sample.write_text("def broken(:\n")
        self.command("git", "add", "sample.py")
        self.sample.write_text("value = 2\n")
        denial = self.command("git", "commit", "-qm", "Reject invalid staged bytes", ok=False)
        self.assertIn("invalid Python syntax", denial)
        self.command("git", "add", "sample.py")
        self.sample.write_text("this is ! unstaged\n")
        self.command("git", "commit", "-qm", "Accept valid staged bytes.")
        self.assertEqual(self.command("git", "show", "HEAD:sample.py"), "value = 2\n")
        self.assertIn("unstaged", self.sample.read_text())
        self.assertEqual(self.record("state")["event"], "post-commit")
        self.assertGreater(self.record("commit-msg")["subject_length"], 0)
        self.command("git", "push", "-q", "local", "demo")
        self.assertEqual(self.record("results/pre-push")["status"], "passed")
        self.sample.write_text("value = 2\n")
        self.command("git", "switch", "-qc", "topic")
        self.assertEqual(self.record("state")["event"], "post-checkout")
        self.sample.write_text("value = 3\n")
        self.command("git", "add", "sample.py")
        self.command("git", "commit", "-qm", "Change sample")
        self.command("git", "switch", "-q", "demo")
        self.command("git", "merge", "-q", "--ff-only", "topic")
        self.assertEqual(self.record("state")["event"], "post-merge")
        self.assertEqual(self.record("state")["event_paths"], ["sample.py"])
        self.assertTrue((self.local / "handoff.md").is_file())
