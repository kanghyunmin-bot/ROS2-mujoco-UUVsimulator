"""Check evidence provenance and figure boundaries without a simulator."""

import csv
import json
from xml.etree import ElementTree

import numpy as np
import pytest

from tools import ut27_results as paper


def test_scalar_table_and_escaped_graph(tmp_path):
    rows = [dict(name="a&b", value=1.2)]
    paper.table(tmp_path, "data", rows)
    assert json.loads((tmp_path / "data.json").read_bytes()) == rows
    with (tmp_path / "data.csv").open() as stream:
        assert list(csv.DictReader(stream)) == [dict(name="a&b", value="1.2")]
    paper.figure(tmp_path, "chart", "CPU & GPU", "<scope>", ["x"], [("A", [0.]), ("B", [1.2])])
    root = ElementTree.parse(tmp_path / "chart.svg").getroot()
    assert "CPU & GPU" in list(root.itertext())
    with pytest.raises(ValueError):
        paper.figure(tmp_path, "bad", "", "", ["x"], [("A", [0.]), ("B", [np.nan])])


def test_changed_commands_or_configuration_are_rejected():
    meta = dict.fromkeys(("revision", "profile", "scene_sha256", "profile_sha256", "input_sha256", "scenario",
                          "n", "warmup_s", "wiring", "actuator_order", "initial_pose", "initial_twist"), 1)
    original = (meta, {"pwm": np.ones((2, 6))})
    paper.matched(original, original)
    with pytest.raises(ValueError, match="profile"):
        paper.matched(original, ({**meta, "profile": "other"}, original[1]))
    with pytest.raises(AssertionError):
        paper.matched(original, (meta, {"pwm": np.zeros((2, 6))}))


def test_world_count_and_recorded_ticks_are_required(tmp_path):
    folder = tmp_path / "w2"
    folder.mkdir()
    (folder / "result.json").write_text('{"worlds":2, "steps":5}')
    (folder / "worlds.csv").write_text("ticks\n5\n4\n")
    with pytest.raises(ValueError, match="Incomplete batch"):
        paper.worlds(tmp_path, tmp_path)


def test_board_samples_include_the_desktop_and_process_startup(tmp_path):
    path = tmp_path / "board.csv"
    path.write_text("time,gpu,memory,temp\na, 2 %, 118 MiB, 40\nb, 88 %, 501 MiB, 43\n")
    assert paper.board(path) == dict(board_samples=2, board_mean_utilization_pct=45., board_peak_used_mib=501.)


def test_observation_is_not_a_motion_record(tmp_path):
    folder = tmp_path / "plain-observation-1"
    folder.mkdir()
    (folder / "observation.json").write_text('{"complete":true,"closed_loop_motion":"passed"}')
    with pytest.raises(ValueError, match="Unexpected"):
        paper.passive(tmp_path, tmp_path)
