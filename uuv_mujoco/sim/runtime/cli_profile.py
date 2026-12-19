"""Profile and hydrodynamics CLI options for the UUV MuJoCo runner."""

from __future__ import annotations

import argparse
from pathlib import Path


def add_profile_args(
    parser: argparse.ArgumentParser,
    *,
    scenes_dir: Path,
    profile_path: Path,
    thruster_perf_path: Path,
) -> None:
    parser.add_argument("--vehicle-manifest", help="Custom vehicle JSON motor mapping")
    parser.add_argument("--sitl-mixer", choices=("vectored",), default=None,
                        help="Explicitly validate a custom vehicle against the local ArduSub VECTORED mixer")
    parser.add_argument("--vehicle", choices=("bluerov2_standard", "custom"), default="bluerov2_standard")
    parser.add_argument(
        "--pwm-layout", choices=("standard", "dfki"), default="standard",
        help="Final ESC PWM wiring. The DFKI option is limited to BlueROV2 recorded-PWM plant replay.",
    )
    parser.add_argument(
        "--scene",
        type=str,
        default=str(scenes_dir / "bluerov2_research_pool_scene.xml"),
        help="MJCF scene path (default: scenes/bluerov2_research_pool_scene.xml)",
    )
    parser.add_argument(
        "--profile",
        type=str,
        default="current",
        help="Simulation profile name (see --list-profiles)",
    )
    parser.add_argument(
        "--profile-file",
        type=str,
        default=str(profile_path),
        help="Simulation profile JSON path",
    )
    parser.add_argument(
        "--thruster-perf-file",
        type=str,
        default=str(thruster_perf_path),
        help="PWM-thrust performance curve JSON file",
    )
    parser.add_argument(
        "--thruster-voltage",
        type=float,
        default=None,
        help="ESC bus voltage in V; interpolate measured T200 curves within 10--20 V. If omitted, use profile value.",
    )
    parser.add_argument(
        "--thruster-voltage-trace",
        type=str,
        default=None,
        help="CSV with sim_time,voltage_v at the ESC bus; starts at 0. Optional .csv.json records provenance and coverage; legacy files hold endpoints.",
    )
    parser.add_argument(
        "--thruster_voltage_time_offset_s",
        type=float,
        default=0.0,
        help="Simulation time [s] corresponding to voltage CSV time 0; align this with the recorded RC replay origin.",
    )
    parser.add_argument(
        "--thruster-voltage-hold-max-age-s",
        type=float,
        default=None,
        help="Use only the latest recorded voltage at each motor update. Fail if absent or older than this many seconds. Default: interpolate in time.",
    )
    parser.add_argument(
        "--buoyancy-scale",
        type=float,
        default=None,
        help="Override profile buoyancy scale at runtime (ex. 0.98 for weaker buoyancy).",
    )
    parser.add_argument(
        "--disable-thruster-perf",
        action="store_true",
        help="Use configured polynomial/gain mapping and ignore the fixed-voltage performance curve JSON",
    )
    parser.add_argument(
        "--thruster-perf-direct",
        action="store_true",
        default=True,
        help=(
            "Default when the performance curve is active: map raw normalized PWM directly "
            "to force and bypass profile command shaping/gain scaling."
        ),
    )
    parser.add_argument(
        "--fluid-model",
        type=str,
        default="current",
        help=(
            "Hydrodynamic model selection. current/ellipsoid uses MuJoCo geom "
            "fluidcoef; distributed/legacy/custom uses the Python-owned contract "
            "and disables MuJoCo built-in fluid to avoid double counting."
        ),
    )
    parser.add_argument(
        "--list-profiles",
        action="store_true",
        help="Print available simulation profiles and exit",
    )
