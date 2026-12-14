"""Offline plotting input contracts with synthetic residual and bag data."""

import json
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
import pytest

from tools import plot_rate_replay as plot


def test_reconstruct_preserves_residual_sign_and_capture_times():
    streams = {"pressure2": np.array([[0., 100.], [1., 200.], [2., 300.]]),
               "attitude": np.array([[0., 0, 0, 0, 1, 2, 3], [2., 0, 0, 0, 3, 4, 5]])}
    pressure = np.array([[0., 50.], [1., 70.], [2., 90.]])
    rates = np.array([[0., .1, -.2, .3], [1., -.1, .2, -.3], [2., .2, .3, .4]])
    values = plot.reconstruct(streams, 0., pressure, rates)
    np.testing.assert_allclose(values["relative_depth_m"]["recorded"], [0, 100/(plot.RHO*plot.G), 200/(plot.RHO*plot.G)])
    np.testing.assert_allclose(values["relative_depth_m"]["modeled"], [0, 120/(plot.RHO*plot.G), 240/(plot.RHO*plot.G)])
    np.testing.assert_allclose(values["wy_rad_s"]["recorded"], [2, 3, 4])
    np.testing.assert_allclose(values["wy_rad_s"]["modeled"], [1.8, 3.2, 4.3])
    with pytest.raises(ValueError, match="span"):
        plot.reconstruct(streams, 1., pressure, rates)


def _fixture(tmp_path):
    bags, cpu, gpu = (tmp_path / name for name in ("bags", "cpu", "cuda"))
    for path in (bags, cpu, gpu):
        path.mkdir()
    sources, streams = {}, {}
    times = np.arange(0, 10.11, .1)
    pressure_source = np.column_stack((times, 100_000 + times * 10))
    attitude = np.column_stack((times, np.zeros((len(times), 3)), times * .1, times * -.2, times * .3))
    for trial in plot.TRIALS:
        bag = bags / trial
        bag.mkdir()
        (bag / "data.db3").write_bytes((trial + "-bag").encode())
        source = {"trial": trial, "derived": True, "time_origin_s": 0., "source_sha256": {"rc-out": trial}}
        (bag / "source.json").write_text(json.dumps(source))
        sources[trial] = {**source, "bag_sha256": [plot.digest(bag / "data.db3")]}
        streams[trial] = {"pressure2": pressure_source, "attitude": attitude}
    reports = []
    for device, directory in (("cpu", cpu), ("cuda", gpu)):
        report = {"complete": True, "fcu_enabled": False, "profile": "standard", "sources": sources,
                  "config_sha256": "config", "scene_sha256": "scene", "versions": {"newton": "1"}, "windows": []}
        for trial in plot.TRIALS:
            folder = directory / trial / "newton-mujoco/2000"
            folder.mkdir(parents=True)
            sample_times = np.arange(0, 10.001, .1)
            multiplier = 1 if device == "cpu" else 2
            pressure = np.column_stack((sample_times, multiplier * sample_times))
            rates = np.column_stack((sample_times, multiplier * sample_times / 10,
                                     multiplier * sample_times / 20, -multiplier * sample_times / 30))
            np.savetxt(folder / "pressure.csv", pressure, delimiter=",", header="t_s,residual_pa", comments="")
            np.savetxt(folder / "rates.csv", rates, delimiter=",", header="t_s,wx_rad_s,wy_rad_s,wz_rad_s", comments="")
            values = plot.reconstruct(streams[trial], 0., pressure, rates)
            horizons = {}
            for h in plot.HORIZONS:
                metric = []
                for channel in plot.CHANNELS:
                    data = values[channel]
                    mask = data["time_s"] <= h + 1e-8
                    error = data["modeled"][mask] - data["recorded"][mask]
                    metric.append(float(np.sqrt(np.mean(error**2))))
                horizons[str(h)] = {"relative_depth_m": {"rmse": metric[:1]}, "rates_rad_s": {"rmse": metric[1:]}}
            report["windows"].append({"trial": trial, "engine": "newton-mujoco", "requested_physics_hz": 2000,
                                      "actual_timestep_s": .0005, "timestep_s": .0005, "start_s": 0.,
                                      "actual_device": "cuda:0" if device == "cuda" else "cpu",
                                      "fcu_enabled": False, "horizons": horizons})
        (directory / "results.json").write_text(json.dumps(report))
        reports.append(report)
    return bags, cpu, gpu, streams, reports


def test_build_and_write_match_source_and_report(monkeypatch, tmp_path):
    bags, cpu, gpu, streams, _ = _fixture(tmp_path)
    monkeypatch.setattr(plot, "read_trial", lambda path: streams[Path(path).name])
    rows, metadata = plot.build(cpu, bags, gpu)
    assert metadata["sources"]["7m"]["trial"] == "7m"
    assert len(rows) == 2 * 4 * 101
    assert rows[1]["cuda"] != rows[1]["cpu"]
    output = tmp_path / "output"
    plot.write_results(output, rows, metadata)
    assert ET.parse(output / "motion.svg").getroot().tag.endswith("svg")
    assert "reused regression" in (output / "motion.svg").read_text()
    assert (output / "motion.csv").exists()
    with pytest.raises(FileExistsError):
        plot.write_results(output, rows, metadata)


def test_mismatch_bag_or_report_fails(monkeypatch, tmp_path):
    bags, cpu, gpu, streams, reports = _fixture(tmp_path)
    monkeypatch.setattr(plot, "read_trial", lambda path: streams[Path(path).name])
    reports[1]["config_sha256"] = "different"
    (gpu / "results.json").write_text(json.dumps(reports[1]))
    with pytest.raises(ValueError, match="config_sha256"):
        plot.build(cpu, bags, gpu)
    (bags / "random/data.db3").write_bytes(b"changed")
    with pytest.raises(ValueError, match="Bag hash"):
        plot.build(cpu, bags)


def test_different_capture_schedule_rejected(monkeypatch, tmp_path):
    bags, cpu, gpu, streams, _ = _fixture(tmp_path)
    monkeypatch.setattr(plot, "read_trial", lambda path: streams[Path(path).name])
    path = gpu / "random/newton-mujoco/2000/pressure.csv"
    data = np.loadtxt(path, delimiter=",", skiprows=1)
    data[3, 0] += .01
    np.savetxt(path, data, delimiter=",", header="t_s,residual_pa", comments="")
    with pytest.raises(ValueError, match="schedules"):
        plot.build(cpu, bags, gpu)
