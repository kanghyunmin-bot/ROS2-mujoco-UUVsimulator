"""Audit recorded ROS 2 inputs without modifying or converting the source.

The eligibility check applies the existing importer's message, frame, receive
clock and header clock rules. It also checks the supplied thrust voltage range.
A passing audit is preliminary and does not replace the complete importer.
"""
from __future__ import annotations

import argparse
from collections import Counter
import json
import math
from pathlib import Path

import numpy as np
from rosbags.highlevel import AnyReader

# vehicle_inputs initializes the existing standalone import paths.
from tools.vehicle_inputs import cal  # noqa: F401
from import_bags import ROLE_TYPES, _store, _values, inspect_bag
from sim.physics.thruster_voltage import measured_voltage_surface


def audit(path, *, motor_count, velocity_frame, curve, mapping=None, max_gap_s=.25):
    """Stream selected topics and report compatibility with the strict importer."""
    path, curve = Path(path).resolve(), Path(curve).resolve()
    if not path.exists():
        raise ValueError(f"Missing ROS bag: {path}")
    if not isinstance(motor_count, int) or isinstance(motor_count, bool) or motor_count < 1:
        raise ValueError("motor_count must be a positive integer")
    if velocity_frame not in {"body_flu", "body_frd"}:
        raise ValueError("velocity_frame must be body_flu or body_frd")
    if not math.isfinite(max_gap_s) or max_gap_s <= 0:
        raise ValueError("max_gap_s must be positive and finite")
    mapping = mapping or {}
    if not isinstance(mapping, dict) or set(mapping) - set(ROLE_TYPES):
        raise ValueError("Topic mapping must use known role names")
    table = json.loads(curve.read_text())
    surface = measured_voltage_surface(table, include_rpm=True)
    voltages = surface["voltage_grid"]
    limits = [float(voltages[0]), float(voltages[-1])]
    info = inspect_bag(path)
    roles, blockers = {}, []
    with AnyReader([path], default_typestore=_store()) as reader:
        selected = {}
        for role, types in ROLE_TYPES.items():
            matches = [c for c in reader.connections if c.msgtype in types
                       and (role not in mapping or c.topic == mapping[role])]
            if len(matches) != 1:
                blockers.append(f"{role}: expected one matching topic, found {len(matches)}; specify --topic {role}=TOPIC")
                continue
            c = matches[0]
            selected[c.id] = role
            roles[role] = dict(topic=c.topic, type=c.msgtype, count=0, frames={}, channel_counts={},
                               first_ns=None, last_ns=None, max_gap_s=0., nonpositive_gaps=0,
                               header_present=False, first_header_ns=None, last_header_ns=None,
                               header_nonpositive_gaps=0, min_header_offset_s=None, max_header_offset_s=None,
                               first_header_offset_s=None, last_header_offset_s=None, header_offset_drift_s=None,
                               value_errors={}, voltage_v=None)
        frames, channels, errors = {}, {}, {}
        for role in roles:
            frames[role], channels[role], errors[role] = Counter(), Counter(), Counter()
        # An empty connection filter tells rosbags to read every topic.
        connections = [c for c in reader.connections if c.id in selected]
        messages = reader.messages(connections=connections) if connections else ()
        for connection, ns, raw in messages:
            role = selected[connection.id]
            item = roles[role]
            msg = reader.deserialize(raw, connection.msgtype)
            item['count'] += 1
            ns = int(ns)
            if item['first_ns'] is None:
                item['first_ns'] = ns
            if item['last_ns'] is not None:
                dt = (ns - item['last_ns']) * 1e-9
                item['max_gap_s'] = max(item['max_gap_s'], dt)
                item['nonpositive_gaps'] += dt <= 0
            item['last_ns'] = ns
            stamp = msg.header.stamp
            header = int(stamp.sec) * 1_000_000_000 + int(stamp.nanosec)
            offset = (ns - header) * 1e-9
            if item['first_header_ns'] is None:
                item['first_header_ns'] = header
                item['first_header_offset_s'] = offset
            item['last_header_offset_s'] = offset
            if item['last_header_ns'] is not None:
                item['header_nonpositive_gaps'] += header <= item['last_header_ns']
            item['last_header_ns'] = header
            item['header_present'] = item['header_present'] or bool(header)
            item['min_header_offset_s'] = offset if item['min_header_offset_s'] is None else min(item['min_header_offset_s'], offset)
            item['max_header_offset_s'] = offset if item['max_header_offset_s'] is None else max(item['max_header_offset_s'], offset)
            frames[role][str(msg.header.frame_id)] += 1
            if role == 'rc-out':
                channels[role][str(len(msg.channels))] += 1
            if role == 'battery' and math.isfinite(float(msg.voltage)):
                value = float(msg.voltage)
                if item['voltage_v'] is None:
                    item['voltage_v'] = {'min': value, 'max': value}
                else:
                    item['voltage_v']['min'] = min(item['voltage_v']['min'], value)
                    item['voltage_v']['max'] = max(item['voltage_v']['max'], value)
            try:
                values = _values(role, msg, motor_count, velocity_frame)
                if not np.isfinite(np.asarray(values, dtype=float)).all():
                    raise ValueError("nonfinite values")
            except (ValueError, TypeError, AttributeError) as exc:
                errors[role][str(exc)] += 1
        for role, item in roles.items():
            item['frames'], item['channel_counts'], item['value_errors'] = dict(frames[role]), dict(channels[role]), dict(errors[role])
            if item['count'] < 2:
                blockers.append(f"{role}: at least two messages are required")
            if item['nonpositive_gaps'] or item['max_gap_s'] > max_gap_s + 1e-9:
                blockers.append(f"{role}: receive timestamps are unordered or gap exceeds {max_gap_s} s")
            if item['header_present']:
                item['header_offset_drift_s'] = item['last_header_offset_s'] - item['first_header_offset_s']
                if (item['header_nonpositive_gaps'] or max(abs(item['min_header_offset_s']),
                                                           abs(item['max_header_offset_s'])) > max_gap_s + 1e-9):
                    blockers.append(f"{role}: header clock is unordered or differs from bag clock by more than {max_gap_s} s")
            else:
                item['min_header_offset_s'] = item['max_header_offset_s'] = None
                item['first_header_offset_s'] = item['last_header_offset_s'] = None
            for error, count in errors[role].items():
                blockers.append(f"{role}: {error} ({count} messages)")
        battery = roles.get('battery', {}).get('voltage_v')
        if battery and (battery['min'] < limits[0] or battery['max'] > limits[1]):
            blockers.append(f"battery: voltage {battery['min']:.4g}–{battery['max']:.4g} V exceeds thrust table {limits[0]:.4g}–{limits[1]:.4g} V")
        common = None
        if len(roles) == len(ROLE_TYPES) and all(x['count'] >= 2 for x in roles.values()):
            common = (min(x['last_ns'] for x in roles.values()) - max(x['first_ns'] for x in roles.values())) * 1e-9
            if common <= 0:
                blockers.append("Selected streams have no common interval")
    return dict(source=str(path), motor_count=motor_count, velocity_frame=velocity_frame, max_gap_s=max_gap_s,
                thrust_curve=str(curve), thrust_voltage_range_v=limits, topics=info['topics'], roles=roles,
                common_interval_s=common, blockers=blockers, strict_import_eligible=not blockers,
                limitation="Preliminary input audit only. The full importer, configuration and physical checks remain necessary.")


def _mapping(values):
    result = {}
    for value in values:
        key, sep, name = value.partition('=')
        if not sep or key not in ROLE_TYPES or not name or key in result:
            raise ValueError("Topic arguments must use distinct ROLE=TOPIC pairs")
        result[key] = name
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('bag', type=Path)
    parser.add_argument('--motor-count', type=int, required=True)
    parser.add_argument('--velocity-frame', choices=('body_flu', 'body_frd'), required=True)
    parser.add_argument('--curve', type=Path, required=True)
    parser.add_argument('--topic', action='append', default=[], metavar='ROLE=TOPIC')
    parser.add_argument('--max-gap-s', type=float, default=.25)
    parser.add_argument('--output', type=Path)
    parser.add_argument('--require-eligible', action='store_true')
    args = parser.parse_args()
    try:
        if args.output and (args.output.exists() or args.output.resolve().is_relative_to(args.bag.resolve())):
            raise ValueError("Output must be a new path outside the source bag")
        report = audit(args.bag, motor_count=args.motor_count, velocity_frame=args.velocity_frame,
                       curve=args.curve, mapping=_mapping(args.topic), max_gap_s=args.max_gap_s)
        content = json.dumps(report, indent=2, allow_nan=False) + '\n'
        if args.output:
            with args.output.open('x') as stream:
                stream.write(content)
        else:
            print(content, end='')
        if args.require_eligible and not report['strict_import_eligible']:
            parser.exit(2, "Recorded data do not meet strict import requirements. See the audit report.\n")
    except (OSError, ValueError, TypeError, KeyError, RuntimeError) as exc:
        parser.exit(1, f"Vehicle bag audit: {exc}\n")


if __name__ == '__main__':
    main()
