"""Check dynamic timing reports against independent trace and control evidence."""
import json

import numpy as np
import pytest

from tools.blue_tick_report import trial
from tools.step_report import summarize


@pytest.fixture
def recording(tmp_path):
    dt = .0005
    scheduled = np.arange(30) * dt
    costs = np.full(30, .0002)
    costs[[3, 8]] = .0006
    # The following start is delayed when a step exceeds its budget.
    started = scheduled.copy()
    for i in range(1, len(started)):
        started[i] = max(started[i], started[i - 1] + costs[i - 1])
    np.column_stack((scheduled, started, started + costs, np.full(30, dt))).astype('=f8').tofile(tmp_path / 'steps.bin')
    timing = summarize(tmp_path / 'steps.bin', 0, .01)
    station = dict(engine='newton-mujoco', device='cpu', cuda_graph=False,
                   dynamic=dict(start_monotonic_s=0., elapsed_s=.01, samples=20, pwm_changes=2,
                                neutral_pwm=[1500] * 6),
                   timing=dict(wall_s=.011, clock_messages=3, sequence_gaps=0),
                   sensors={name: dict(packets=3, discontinuities=0)
                            for name in ('imu', 'bar30', 'dvl', 'ping360')},
                   manual_disarmed=True, end_armed=False, decode_errors=[])
    (tmp_path / 'revision.txt').write_text('a' * 40 + '\n')
    (tmp_path / 'timing.json').write_text(json.dumps(timing))
    (tmp_path / 'station.json').write_text(json.dumps(station))
    return tmp_path


def test_metrics_and_absolute_indices(recording):
    result = trial(recording)
    assert result['completed'] == 20
    assert result['over_budget_pct'] == pytest.approx(10.)
    assert not result['deadline_pass']
    assert result['quality']['passed']
    assert result['quality']['clock_messages'] == 3
    assert result['quality']['sensor_packets'] == dict(imu=3, bar30=3, dvl=3, ping360=3)
    assert sum(g['samples'] for g in result['modulo_five']) == 20
    assert result['modulo_five'][3]['over_budget'] == 2
    assert result['modulo_five'][3]['share_of_all_overruns_pct'] == 100


def test_delivery_and_control_failures_are_visible(recording):
    path = recording / 'station.json'
    station = json.loads(path.read_text())
    station['sensors']['dvl']['discontinuities'] = 1
    station['dynamic']['pwm_changes'] = 0
    station['end_armed'] = True
    path.write_text(json.dumps(station))
    result = trial(recording)
    assert not result['quality']['passed']
    assert result['quality']['clock_and_sensor_gaps']['dvl'] == 1
    assert not result['quality']['disarmed']


@pytest.mark.parametrize('damage', ['timing', 'window', 'missing_sensor', 'truncated_trace'])
def test_inconsistent_evidence_is_rejected(recording, damage):
    if damage == 'timing':
        path = recording / 'timing.json'
        timing = json.loads(path.read_text())
        timing['hz'] += 1
        path.write_text(json.dumps(timing))
    elif damage in ('window', 'missing_sensor'):
        path = recording / 'station.json'
        station = json.loads(path.read_text())
        if damage == 'window':
            station['dynamic']['start_monotonic_s'] += .01
        else:
            del station['sensors']['dvl']
        path.write_text(json.dumps(station))
    else:
        with (recording / 'steps.bin').open('ab') as stream:
            stream.write(b'bad')
    with pytest.raises(ValueError):
        trial(recording)


def test_observer_conditions_come_from_the_station_log(recording):
    assert trial(recording)["staged"] is None
    (recording / "station.log").write_text(
        "[profile] using 'bluerov2_cad' from config\n[zenoh] staged_observations=1\n"
    )
    result = trial(recording)
    assert result["staged"] is True
    assert result["profile"] == "bluerov2_cad"
