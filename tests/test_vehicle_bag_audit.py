"""Exercise streaming, read-only validation of actual serialized ROS messages."""
import json
from pathlib import Path

from tools import vehicle_bag_audit
from test_import_bags import make_bag


def curve(tmp_path, voltages=(10., 16.)):
    path = tmp_path / 'curve.json'
    path.write_text(json.dumps({'curves': [dict(voltage_v=v, pwm_us=[1100, 1300, 1500, 1700, 1900],
                                               force_n=[-2, -1, 0, 1, 2], rpm=[100, 50, 0, 50, 100])
                                           for v in voltages]}))
    return path


def test_good_bag_reports_alignment_and_voltage(tmp_path):
    bag = make_bag(tmp_path / 'bag')
    result = vehicle_bag_audit.audit(bag, motor_count=6, velocity_frame='body_flu', curve=curve(tmp_path))
    assert result['strict_import_eligible'] and not result['blockers']
    assert result['roles']['battery']['voltage_v'] == {'min': 15.5, 'max': 15.5}
    assert result['roles']['attitude']['frames'] == {'base_link': 51}
    assert result['roles']['velocity']['count'] == 51
    assert result['common_interval_s'] == 5.


def test_bag_reports_voltage_frame_clock_and_mapping_blockers(tmp_path):
    bag = make_bag(tmp_path / 'bag', duplicate=True, velocity_id='dvl_sensor', header_delay=3_000_000_000)
    result = vehicle_bag_audit.audit(bag, motor_count=6, velocity_frame='body_flu', curve=curve(tmp_path, (10., 14.)))
    assert not result['strict_import_eligible']
    assert any('velocity' in x and 'topic' in x for x in result['blockers'])
    assert any('voltage' in x for x in result['blockers'])
    mapped = vehicle_bag_audit.audit(bag, motor_count=6, velocity_frame='body_flu',
                                     curve=curve(tmp_path), mapping={'velocity': '/velocity'})
    assert any('clock' in x for x in mapped['blockers'])
    assert 'dvl_sensor' in mapped['roles']['velocity']['frames']
    assert any('base_link' in x for x in mapped['blockers'])


def test_missing_and_incompatible_channels_are_reported(tmp_path):
    bag = make_bag(tmp_path / 'bag', velocity=False, motors=2)
    result = vehicle_bag_audit.audit(bag, motor_count=6, velocity_frame='body_flu', curve=curve(tmp_path))
    assert not result['strict_import_eligible']
    assert any('velocity' in b for b in result['blockers'])
    assert any('fewer channels' in b for b in result['blockers'])
    assert result['roles']['rc-out']['channel_counts'] == {'2': 51}


def test_audit_uses_measured_voltage_range_not_extrapolation(tmp_path):
    bag = make_bag(tmp_path / 'bag')
    performance = curve(tmp_path, (10., 14., 22.2))
    result = vehicle_bag_audit.audit(bag, motor_count=6, velocity_frame='body_flu', curve=performance)
    assert result['thrust_voltage_range_v'] == [10., 14.]
    assert any('voltage' in b for b in result['blockers'])


def test_no_matching_topics_produces_a_report(tmp_path):
    bag = make_bag(tmp_path / 'bag')
    result = vehicle_bag_audit.audit(
        bag, motor_count=6, velocity_frame='body_flu', curve=curve(tmp_path),
        mapping={role: '/absent' for role in vehicle_bag_audit.ROLE_TYPES},
    )
    assert not result['strict_import_eligible'] and not result['roles']
    assert len(result['blockers']) == len(vehicle_bag_audit.ROLE_TYPES)
