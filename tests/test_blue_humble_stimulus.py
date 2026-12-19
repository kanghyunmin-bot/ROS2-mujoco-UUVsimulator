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


def test_bad_clock_rejected_before_fixture_setup(tmp_path, monkeypatch):
    monkeypatch.setenv("UUV_HUMBLE_CLOCK", "unknown")
    monkeypatch.delenv("ARDUPILOT_ROOT", raising=False)
    dest = tmp_path / "unused"
    result = subprocess.run(["bash", "tools/blue_humble/run.sh", str(dest), "cpu", "60", "45"],
                            capture_output=True, text=True)
    assert result.returncode == 2 and "UUV_HUMBLE_CLOCK" in result.stderr
    assert not dest.exists()


def test_humble_sub_home_matches_json_water_surface():
    import shlex

    script = Path("tools/blue_humble/run.sh").read_text().replace('\\\n', " ")
    launch, = [line for line in script.splitlines() if 'exec "$root/build/sitl/bin/ardusub"' in line]
    args = shlex.split(launch)
    assert [arg for arg in args if arg.startswith("--home")] == [
        "--home=-35.363262,149.165237,0,353"
    ]
