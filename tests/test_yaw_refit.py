"""Check bounded training selection without requiring recorded bags."""
from copy import deepcopy

import pytest

from tools import yaw_refit


def scored(objective=1., depth=1., contacts=0):
    return dict(objective=objective, contacts=contacts,
                horizons={str(h): dict(depth_m=depth) for h in yaw_refit.HORIZONS})


def test_profiles_only_vary_yaw_and_include_the_exact_baseline():
    profile = dict(yaw_torque_scale=.4, linear_damping_angular=[1., 2., 4.], buoyancy_scale=1.1)
    profiles = yaw_refit.candidates(profile)
    assert len(profiles) == 9
    assert profiles['baseline'] == profile
    assert profile['linear_damping_angular'] == [1., 2., 4.]
    for value in profiles.values():
        assert value['buoyancy_scale'] == 1.1
        assert value['linear_damping_angular'][:2] == [1., 2.]
        assert .3 <= value['yaw_torque_scale'] <= .5
        assert 2 <= value['linear_damping_angular'][2] <= 6


def test_training_depth_safeguard_and_contact_filter():
    scores = {'baseline': scored(), 'good': scored(.8, 1.04),
              'depth': scored(.1, 1.051), 'contact': scored(.2, .9, 1)}
    assert yaw_refit.choose(scores) == 'good'
    scores['good']['objective'] = 1.
    assert yaw_refit.choose(scores) == 'baseline'
    scores['baseline']['contacts'] = 1
    with pytest.raises(ValueError, match='Baseline contact'):
        yaw_refit.choose(scores)


def test_pooled_score_uses_sample_counts_and_rejects_missing_windows():
    h = {'relative_depth_m': {'n': 2, 'rmse': [.3]},
         'rates_rad_s': {'n': 2, 'rmse': [0., 0., .1]}}
    row = dict(horizons={str(k): deepcopy(h) for k in yaw_refit.HORIZONS},
               yaw={str(k): {'n': 4, 'rmse': [.4]} for k in yaw_refit.HORIZONS}, contact_steps=0)
    result = yaw_refit.score([deepcopy(row) for _ in range(15)])
    assert result['objective'] == pytest.approx((.4**2 + (.1/.2)**2)/2)
    assert result['horizons']['10']['depth_m'] == pytest.approx(.3)
    with pytest.raises(ValueError, match='15 training'):
        yaw_refit.score([row])


def test_windows_require_identical_nonduplicated_trials():
    rows = [dict(trial=t, index=i, start_s=float(i)) for t in ('a', 'b') for i in range(3)]
    yaw_refit.validate_windows({'one': rows, 'two': deepcopy(rows)}, ('a', 'b'))
    altered = deepcopy(rows)
    altered[0]['start_s'] += 0.01
    with pytest.raises(ValueError, match='different window'):
        yaw_refit.validate_windows({'one': rows, 'two': altered}, ('a', 'b'))
    altered[0] = altered[1]
    with pytest.raises(ValueError, match='duplicate'):
        yaw_refit.validate_windows({'one': altered}, ('a', 'b'))


def test_freeze_rejects_modified_profile_training_and_sources(tmp_path, monkeypatch):
    source, output = tmp_path / 'source', tmp_path / 'out'
    source.mkdir()
    output.mkdir()
    base = dict(yaw_torque_scale=.4, linear_damping_angular=[1., 2., 4.], buoyancy_scale=1.1)
    yaw_refit.fit.save(source / 'original.json', {'offline_candidate': base})
    monkeypatch.setattr(yaw_refit.fit, 'provenance', lambda _: {'bag': 'hash'})
    monkeypatch.setattr(yaw_refit.fit, 'check_freeze', lambda *_: 'original')
    profiles = yaw_refit.candidates(base)
    for name, profile in profiles.items():
        yaw_refit.fit.save(output / f'{name}.json', {'offline_candidate': profile})
    hashes = {name: yaw_refit.fit.cal.sha256(output / f'{name}.json') for name in profiles}
    contract = dict(sources={'bag': 'hash'}, prior_selection='original', profile_hashes=hashes)
    h = {'relative_depth_m': {'n': 2, 'rmse': [.3]}, 'rates_rad_s': {'n': 2, 'rmse': [0., 0., .1]}}
    rows = [dict(trial=t, index=i, start_s=float(i),
                 horizons={str(k): deepcopy(h) for k in yaw_refit.HORIZONS},
                 yaw={str(k): {'n': 4, 'rmse': [.4]} for k in yaw_refit.HORIZONS}, contact_steps=0)
            for t in yaw_refit.fit.cal.TRAINING for i in range(3)]
    records = {name: deepcopy(rows) for name in profiles}
    scores = {name: yaw_refit.score(value) for name, value in records.items()}
    frozen = dict(contract_sha256=yaw_refit.fit.digest(contract), training_sha256=yaw_refit.fit.digest(records),
                  selected='baseline', scores=scores)
    for name, value in [('contract', contract), ('training', records), ('freeze', frozen)]:
        yaw_refit.fit.save(output / f'{name}.json', value)
    assert yaw_refit.check_freeze(tmp_path, source, output) == 'baseline'
    (output / 'baseline.json').write_text('{}')
    with pytest.raises(ValueError, match='profile changed'):
        yaw_refit.check_freeze(tmp_path, source, output)


def test_refuse_unobservable_global_yaw_scale():
    base = dict(yaw_torque_scale=.4, linear_damping_angular=[1., 2., 4.])
    with pytest.raises(ValueError, match='overrides'):
        yaw_refit.candidates({**base, 'yaw_torque_thruster_scales': {'left': .8}})
    with pytest.raises(ValueError, match='positive finite'):
        yaw_refit.candidates({**base, 'yaw_torque_scale': 4.01})
    with pytest.raises(ValueError, match='positive finite'):
        yaw_refit.candidates({**base, 'linear_damping_angular': [1., 2., -1.]})


def test_joint_selection_requires_both_yaw_horizons_and_depth():
    short = {key: scored(objective=value) for key, value in [('baseline', 1.), ('good', .8), ('bad', .5)]}
    for name in short:
        for h in yaw_refit.HORIZONS:
            short[name]['horizons'][str(h)]['yaw_rad'] = 1. if name == 'baseline' else .9
    def long(yaw, depth=1., contacts=0):
        return dict(yaw_rad={'rmse': yaw}, yaw_rate_rad_s={'rmse': .1},
                    depth_m={'rmse': depth}, contact_steps=contacts)
    metrics = {'baseline': long(1.), 'good': long(.8), 'bad': long(.7, 1.06)}
    assert yaw_refit.choose_joint(short, metrics) == 'good'
    metrics['good']['yaw_rad']['rmse'] = 1.1
    assert yaw_refit.choose_joint(short, metrics) == 'baseline'
    short['good']['horizons']['10']['yaw_rad'] = 1.1
    metrics['good']['yaw_rad']['rmse'] = .5
    assert yaw_refit.choose_joint(short, metrics) == 'baseline'
