"""Check causal BlueROV2 motor initialization."""
from types import SimpleNamespace
import json
from pathlib import Path

import numpy as np
import pytest

from tools import blue_initial_fit as blue
from sim.physics.thruster_voltage import measured_voltage_surface


def fixture():
    config = json.loads((blue.yaw.fit.cal.replay.RUNTIME / 'config/thruster_performance.json').read_text())
    perf = measured_voltage_surface(config, include_rpm=True)
    perf['native_pwm_directions'] = {'a': 1, 'b': -1}
    names = ['a', 'b']
    actuator = SimpleNamespace(all_thruster_names=names, perf_cfg=perf, state=dict.fromkeys(names, 0.),
        target=dict.fromkeys(names, 0.), rotor_rpm=dict.fromkeys(names, 0.),
        thruster_global=dict(deadzone=0., tau_up=.04, tau_down=.06, command_limit=1., reaction_torque_gain=0.),
        thruster_tau_up=dict.fromkeys(names, None), thruster_tau_down=dict.fromkeys(names, None))
    servo = SimpleNamespace(all_thruster_names=names, raw_map=names, servo_signs=[1, -1], scale=1.)
    times = np.arange(0, 2.01, .1)
    streams = {'rc-out': np.column_stack([times, np.full(len(times), 1700), np.full(len(times), 1700)]),
               'battery': np.column_stack([times, np.full(len(times), 15.)])}
    return actuator, servo, streams


def test_initialization_uses_only_previous_packets_and_motor_directions():
    actuator, servo, streams = fixture()
    assert blue.seed_motor_history(actuator, servo, streams, 1.) == pytest.approx(1.)
    before = actuator.rotor_rpm.copy()
    assert before['a'] > 0 and before['b'] < 0
    other, servo, _ = fixture()
    streams['rc-out'][streams['rc-out'][:, 0] >= 1., 1:] = 1100
    streams['battery'][streams['battery'][:, 0] >= 1., 1] = 19.
    blue.seed_motor_history(other, servo, streams, 1.)
    assert other.rotor_rpm == before


def test_insufficient_or_gapped_history_does_not_invent_a_command():
    actuator, servo, streams = fixture()
    assert blue.seed_motor_history(actuator, servo, streams, .4) == 0.
    assert actuator.rotor_rpm == {'a': 0., 'b': 0.}
    streams['rc-out'] = streams['rc-out'][[0, 10, 20]]
    with pytest.raises(ValueError, match='causal'):
        blue.seed_motor_history(actuator, servo, streams, 1.)


def test_reject_unordered_or_nonfinite_inputs():
    actuator, servo, streams = fixture()
    streams['rc-out'][1, 0] = -1.
    with pytest.raises(ValueError, match='ordered'):
        blue.seed_motor_history(actuator, servo, streams, 1.)
    with pytest.raises(ValueError, match='interval'):
        blue.seed_motor_history(actuator, servo, streams, 1., period=0.)


def test_long_metrics_reports_only_observed_axes_and_signed_errors(tmp_path):
    folder = tmp_path / 'baseline' / 'trial'
    folder.mkdir(parents=True)
    np.savetxt(folder / 'attitude.csv', [[.01, .1, -.2, .3, .4], [.02, -.1, -.2, .1, .2]], delimiter=',', header='t,r,p,y,g')
    np.savetxt(folder / 'rates.csv', [[.02, .2, -.4, .6], [.04, -.2, -.4, .2]], delimiter=',', header='t,r,p,y')
    np.savetxt(folder / 'pressure.csv', [[.1, 0], [.2, 9806.65]], delimiter=',', header='t,p')
    result = blue.long_metrics(tmp_path, {'baseline': [{'trial': 'trial'}]})['baseline']
    assert len(result) == 7 and 'surge' not in result
    assert result['yaw_rad']['bias'] == pytest.approx(.2)
    assert result['pitch_rate_rad_s']['bias'] == pytest.approx(-.4)
    assert result['relative_depth_m']['rmse'] == pytest.approx(2**-.5)


def test_history_starts_after_first_available_packet_despite_rounding():
    actuator, servo, streams = fixture()
    streams['rc-out'][:, 0] += .060363531
    streams['battery'][:, 0] += .060363531
    first = float(streams['rc-out'][0, 0])
    result = blue.seed_motor_history(actuator, servo, streams, first + 1.)
    assert .8 <= result <= 1.


def test_cad_replay_keeps_fitted_coefficients_and_requires_pairs(tmp_path):
    source = {'offline_candidate': {'cob_z_offset': .028, 'thruster_voltage': 14.8}}
    (tmp_path / 'baseline.json').write_text(json.dumps(source))
    profile = blue.cad_profile(tmp_path)
    assert profile['offline_candidate'] == dict(source['offline_candidate'], displacement_source='bluerov2_cad')
    assert json.loads((tmp_path / 'baseline.json').read_text()) == source
    with pytest.raises(ValueError, match='matched'):
        blue.training_scores({'seeded': []})
