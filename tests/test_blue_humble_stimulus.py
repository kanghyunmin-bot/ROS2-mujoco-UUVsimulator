"""Local fixture scheduling and process boundaries without a ROS installation."""
import importlib
from pathlib import Path
import subprocess

import pytest


def test_pulse_and_interruption_schedule(monkeypatch):
    monkeypatch.syspath_prepend(str(Path("tools").resolve()))
    stimulus = importlib.import_module("blue_humble.stimulus")
    for t in [36, 38, 40.79]:
        assert stimulus.command(t, 120) is None
    for t in [16., 41.5]:
        assert stimulus.command(t, 120)[1][4:6] == [1, 1]
    assert stimulus.command(134, 120)[1][4:6] == [1, 0]
    for index, axis in enumerate([1, 0, 2, 3]):
        assert stimulus.command(46 + 8*index, 120)[0][axis] == .22
        assert stimulus.command(50 + 8*index, 120)[0][axis] == -.22
    assert stimulus.command(133, 120)[0] == [0.] * 8


@pytest.mark.parametrize("args", [("cuda", "999", "48"), ("cpu", "5", "48"), ("cpu", "60", "other")])
def test_bad_fixture_options_fail_before_any_launch(tmp_path, args):
    result = subprocess.run(["bash", "tools/blue_humble/run.sh", str(tmp_path/"unused"), *args])
    assert result.returncode == 2
    assert not (tmp_path/"unused").exists()
