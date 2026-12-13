"""Catch Korean text in tracked project files before publishing the English UI and docs."""

from pathlib import Path
import re
import subprocess

import pytest


ROOT = Path(__file__).resolve().parents[1]
HANGUL = re.compile(
    r"[\u1100-\u11ff\u3130-\u318f\ua960-\ua97f\uac00-\ud7ff\uffa0-\uffdc]"
)


def test_project_language():
    """Check paths and source text, including Markdown, messages and browser assets."""
    if not (ROOT / ".git").exists():
        pytest.skip("The project language check requires a Git checkout")
    files = subprocess.check_output(["git", "ls-files", "-z"], cwd=ROOT).decode("utf-8")
    findings = []
    for name in files.split("\0"):
        if not name:
            continue
        if HANGUL.search(name):
            findings.append(name)
        path = ROOT / name
        if path.is_symlink() or not path.is_file():
            continue
        data = path.read_bytes()
        if b"\0" in data:
            continue
        for line_number, line in enumerate(data.decode("utf-8").splitlines(), 1):
            if HANGUL.search(line):
                findings.append(f"{name}:{line_number}")
    assert not findings, "Use English in project files:\n" + "\n".join(findings[:30])


@pytest.mark.parametrize("path", ["tools/zenoh_view.html", "uuv_mujoco/station/index.html"])
def test_viewer_language(path):
    """Keep browser language metadata consistent with the controls."""
    assert '<html lang="en">' in (ROOT / path).read_text(encoding="utf-8")
