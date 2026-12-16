"""Check a complete ArduSub parameter export before a local BlueROV2 trial."""
import argparse
import csv
import json
import math
from pathlib import Path
import re


def _unique(pairs):
    values = {}
    for name, value in pairs:
        if name in values:
            raise ValueError(f"duplicate parameter {name}")
        values[name] = value
    return values


def read_params(path):
    """Read a JSON name/value object or a two-column ArduSub .params export."""
    text = path.read_text(encoding="utf-8")
    if text.lstrip().startswith("{"):
        return json.loads(text, object_pairs_hook=_unique)
    rows = csv.reader(line for line in text.splitlines() if line.strip() and not line.lstrip().startswith("#"))
    return _unique((name.strip(), float(value)) for name, value in rows)


def check_frame(values):
    """Reject missing, reordered and additional motor functions, including extended outputs."""
    required = {"FRAME_CONFIG", *(f"SERVO{i}_FUNCTION" for i in range(1, 17))}
    missing = required.difference(values)
    if missing:
        raise ValueError(f"Incomplete parameter export: {sorted(missing)}")
    motors = {}
    for key, value in values.items():
        if key != "FRAME_CONFIG" and not re.fullmatch(r"SERVO[0-9]+_FUNCTION", key):
            continue
        if type(value) not in (float, int) or not math.isfinite(value) or int(value) != value:
            raise ValueError(f"Invalid parameter {key}")
        if key != "FRAME_CONFIG" and (33 <= value <= 40 or 82 <= value <= 85 or 160 <= value <= 179):
            motors[key] = value
    if values["FRAME_CONFIG"] != 1 or motors != {f"SERVO{i}_FUNCTION": i + 32 for i in range(1, 7)}:
        raise ValueError(f"Expected Vectored frame 1 and motors 1-6 in order, got {values['FRAME_CONFIG']}, {motors}")


def check_standard_sitl(values):
    """Check the specific local outage fixture independently of output functions."""
    check_frame(values)
    expected = {"AHRS_ORIENTATION": 0, "SIM_RC_FAIL": 1}
    for channel in range(1, 7):
        expected[f"MOT_{channel}_DIRECTION"] = 1
        expected[f"SERVO{channel}_REVERSED"] = 0
    for key, required in expected.items():
        actual = values.get(key)
        if type(actual) not in (float, int) or actual != required:
            raise ValueError(f"Expected {key}={required} in Standard SITL, got {actual!r}")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("parameters", type=Path)
    parser.add_argument("--standard-outage", action="store_true",
                        help="Also require the local six-motor direction, mount and radio-loss fixture")
    args = parser.parse_args()
    try:
        check = check_standard_sitl if args.standard_outage else check_frame
        check(read_params(args.parameters))
    except (OSError, ValueError) as error:
        parser.error(str(error))
    if args.standard_outage:
        print("Standard SITL mapping, directions, mount and simulated radio settings verified.")
    else:
        print("Vectored frame 1, six motor outputs in order. Direction and hardware are unverified.")
