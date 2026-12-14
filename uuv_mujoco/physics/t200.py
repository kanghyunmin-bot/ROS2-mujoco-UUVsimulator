"""Single measured T200 motor. No solver, mounting geometry or clock required."""

from dataclasses import dataclass
import json
import math
from pathlib import Path

import numpy as np

from sim.physics.thruster_dynamics import thruster_response
from sim.physics.thruster_force_performance import (
    ESC_DEADBAND_US, native_pwm_direction, rotor_rpm_from_command,
)
from sim.physics.thruster_inflow import ThrusterInflowConfig, apply_thruster_inflow
from sim.physics.thruster_param_defaults import default_thruster_global_params
from sim.physics.thruster_voltage import measured_voltage_surface, select_supply_voltage


@dataclass(frozen=True, slots=True)
class MotorOutput:
    """Signed rotor and shaft loads, and quasi-steady positive electrical draw."""

    rpm: float
    thrust_n: float
    reaction_torque_nm: float
    current_a: float
    power_w: float


def _advance_rotor(curve, name, command, previous, dt, tau_up, tau_down):
    """Scene-axis speed and equivalent drive. Mount direction is applied once."""
    sign = native_pwm_direction(name, curve)
    target = rotor_rpm_from_command(name, command, curve)
    rpm = thruster_response(previous, target, dt, tau_up, tau_down)
    pulse = np.interp(sign * rpm, curve["rotor_rpm_knots"], curve["rotor_pwm_knots"])
    return rpm, sign * float(pulse - 1500.0) / 400.0


def _static_thrust(curve, name, rpm):
    sign = native_pwm_direction(name, curve)
    return sign * float(np.interp(sign * rpm, curve["rotor_rpm_knots"], curve["rotor_force_knots"]))


def _current_pwm(native_drive):
    return 1500.0 if abs(native_drive * 400) <= ESC_DEADBAND_US else 1500.0 + native_drive * 400


def _reaction_torque(force, spin, gain):
    return -spin * force * gain


class T200:
    """Cache one voltage slice. Pass the returned RPM to the next step.

    PWM and signed RPM use the manufacturer's forward axis. Positive relative
    speed means the mount moves along that axis through water. Inflow is off
    unless explicitly enabled. The default response times are uncalibrated.
    """

    def __init__(self, table: Path | None = None, *, tau_up_s: float | None = None,
                 tau_down_s: float | None = None, spin: int = 1,
                 torque_gain_m: float = 0.0, inflow: ThrusterInflowConfig | None = None):
        path = table or Path(__file__).resolve().parents[1] / "config/thruster_performance.json"
        self._curve = measured_voltage_surface(json.loads(path.read_text()), include_rpm=True)
        if "current_surface" not in self._curve:
            raise ValueError("standalone T200 requires measured current curves")
        defaults = default_thruster_global_params()
        self._up = defaults["tau_up"] if tau_up_s is None else tau_up_s
        self._down = defaults["tau_down"] if tau_down_s is None else tau_down_s
        if not all(math.isfinite(t) and t > 0 for t in (self._up, self._down)):
            raise ValueError("response times must be finite and positive")
        if spin not in (-1, 1) or not math.isfinite(torque_gain_m) or torque_gain_m < 0:
            raise ValueError("expected spin +/-1 and finite nonnegative reaction gain")
        self._spin = spin
        self._gain = torque_gain_m
        self._inflow = inflow or ThrusterInflowConfig()

    def step(self, pwm_us: float, voltage_v: float, dt_s: float, previous_rpm: float,
             immersion: float = 1.0, relative_speed_mps: float = 0.0) -> MotorOutput:
        """Evaluate one motor at 1100–1900 us and a measured bus voltage.

        Immersion is the effective force fraction after the air correction.
        Current uses rotor-equivalent PWM even when thrust is reduced. This
        estimate does not model unloading in air or electrical transients.
        """
        if not 1100 <= pwm_us <= 1900 or not 0 <= immersion <= 1:
            raise ValueError("PWM or immersion outside the supported range")
        if dt_s < 0 or not math.isfinite(relative_speed_mps):
            raise ValueError("invalid time interval or relative speed")
        c = self._curve
        if voltage_v != c.get("selected_voltage"):
            select_supply_voltage(c, voltage_v)
        rpm, drive = _advance_rotor(c, "", (pwm_us - 1500.) / 400., previous_rpm,
                                    dt_s, self._up, self._down)
        force = _static_thrust(c, "", rpm) * immersion
        if self._inflow.enabled:
            force = apply_thruster_inflow(
                force, command_fraction=drive, thrust_axis_world=(1., 0., 0.),
                site_velocity_world_mps=(relative_speed_mps, 0., 0.),
                water_velocity_world_mps=(0., 0., 0.), config=self._inflow,
            ).force_n
        amps = float(np.interp(_current_pwm(drive), c["pwm"], c["current_a"]))
        return MotorOutput(rpm, force, _reaction_torque(force, self._spin, self._gain),
                           amps, amps * voltage_v)
