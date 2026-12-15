"""Exercise local job isolation without connecting to a flight controller."""
import json
from types import SimpleNamespace

import pytest

from uuv_mujoco.calibration_jobs import VehicleJobs


def test_restart_selection_and_missing_output(tmp_path):
    lab = VehicleJobs(tmp_path)
    for run in ("first", "second", "unfinished", "contact"):
        (tmp_path / run).mkdir()
        if run != "unfinished":
            (tmp_path / run / "result.json").write_text(json.dumps(dict(
                name=run, version=1, vehicle="test", selected="initial", requires_review=run == "contact",
                kind="import", device="cpu")))
    for name in ("first", "second"):
        assert lab.handle(dict(action="activate", name=name))["active"] == name
    lab = VehicleJobs(tmp_path)
    assert lab.handle(dict(action="status"))["active"] == "second"
    assert lab.handle(dict(action="rollback"))["active"] == "first"
    for name in ("unfinished", "contact", "../test"):
        with pytest.raises(ValueError):
            lab.handle(dict(action="activate", name=name))
    with pytest.raises(ValueError, match="already used"):
        lab.handle(dict(action="build", name="unfinished", source="."))
    assert len(lab.handle(dict(action="status"))["runs"]) == 3


def test_cancel_active_process_and_reject_concurrent_job(tmp_path):
    lab = VehicleJobs(tmp_path / "runs")
    try:
        run = dict(action="build", name="first", source=str(tmp_path / "missing"))
        assert lab.handle(run)["job"]["state"] == "running"
        with pytest.raises(ValueError, match="already running"):
            lab.handle({**run, "name": "second"})
        cancelled = lab.handle(dict(action="stop"))
        assert cancelled["job"]["state"] == "cancelled"
        assert not cancelled["runs"]
    finally:
        lab.stop()


def test_offline_station_disallows_control_and_cross_origin_jobs():
    pytest.importorskip("websockets")
    from uuv_mujoco.viser_app import Console

    console = Console(None, 8765, offline=True)
    ws = SimpleNamespace(respond=lambda code, msg: code)
    headers = dict(Host="127.0.0.1:8765", Origin="http://127.0.0.1:8765", Upgrade="websocket")
    req = SimpleNamespace(path="/calibrate", headers=headers)
    assert console._request(ws, req) is None
    req.path = "/control"
    assert console._request(ws, req) == 403
    req.path = "/calibrate"
    headers["Origin"] = "http://example.org"
    assert console._request(ws, req) == 403


def test_draft_job_creates_inspectable_input_and_rejects_reuse(tmp_path):
    from tools.vehicle_example import create

    source = tmp_path / 'source'
    create(source)
    lab = VehicleJobs(tmp_path / 'workspace')
    payload = dict(action='draft', name='sample', model=str(source / 'model/hull.stl'),
                   train=[f'pulse={source / "bags/pulse"}'], holdout=[f'turn={source / "bags/turn"}'],
                   template=str(source / 'import.json'))
    try:
        status = lab.handle(payload)
        assert status['job']['state'] == 'running' and status['job']['action'] == 'draft'
        with pytest.raises(ValueError, match='already running'):
            lab.handle(payload)
        lab.process.wait(timeout=30)
        status = lab.handle(dict(action='status'))
        assert status['job']['state'] == 'completed'
        assert status['job']['source'] == str(lab.root / 'inputs/sample')
        result = lab.handle(dict(action='inspect', source=status['job']['source']))
        assert not result['errors'] and result['name'] == 'sample'
        with pytest.raises(ValueError, match='already used'):
            lab.handle(payload)
    finally:
        lab.stop()


def test_draft_refuses_workspace_inputs_symlink(tmp_path):
    root = tmp_path / 'runs'
    root.mkdir()
    (root / 'inputs').symlink_to(tmp_path, target_is_directory=True)
    lab = VehicleJobs(root)
    with pytest.raises(ValueError, match='symbolic'):
        lab.handle(dict(action='draft', name='sample', model='missing.stl', train=[], holdout=[]))
    assert not (tmp_path / 'sample').exists()
