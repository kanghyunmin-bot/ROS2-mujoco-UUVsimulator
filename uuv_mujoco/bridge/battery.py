"""Estimate ESC-bus load and consumption from the active measured T200 curves.

This is quasi-steady propulsion telemetry, not measured battery telemetry. It
does not change thrust or bus voltage. Absolute SOC requires pack parameters.
"""

from __future__ import annotations

import math
import os

import numpy as np

from sim.physics.thruster_force_performance import ESC_DEADBAND_US, native_pwm_direction


def _setting(key, default=None):
    raw = os.environ.get("UUV_BATTERY_" + key)
    return default if raw is None else float(raw)


def _unavailable(reason):
    return dict(valid=False, source="unavailable", reason=reason, voltage_source=None,
                voltage_v=None, current_a=None, power_w=None, consumed_ah=None,
                consumed_wh=None, capacity_ah=None, soc_fraction=None, aux_w=None)


class BatteryEstimate:
    """Integrate positive discharge current and power using simulation seconds."""

    def __init__(self, actuators):
        self.actuators = actuators
        self.capacity = _setting("CAPACITY_AH")
        self.initial = _setting("INITIAL_SOC")
        self.aux_w = _setting("AUX_W", 0.0)
        if self.capacity is not None and not (math.isfinite(self.capacity) and self.capacity > 0):
            raise ValueError("UUV_BATTERY_CAPACITY_AH must be finite and positive")
        if self.initial is not None and not 0 <= self.initial <= 1:
            raise ValueError("UUV_BATTERY_INITIAL_SOC must be a fraction in [0, 1]")
        if not math.isfinite(self.aux_w) or self.aux_w < 0:
            raise ValueError("UUV_BATTERY_AUX_W must be finite and nonnegative")
        self.previous = None
        self.ah = self.wh = 0.0
        self.gap = False

    def sample(self, t):
        """Estimate the draw at rotor-equivalent PWM, respecting mounted direction."""
        if self.previous and t < self.previous[0]:
            self.previous = None
            self.ah = self.wh = 0.0
            self.gap = False

        motors = self.actuators
        cfg = motors.perf_cfg
        if not (cfg.get("active") and cfg.get("direct") and "current_a" in cfg):
            return self._missing("direct_current_curve_required")
        voltage = cfg.get("selected_voltage")
        if voltage is None or not 10 <= voltage <= 20:
            return self._missing("unsupported_voltage")

        # The direct model already maps rotor response back to scene-axis PWM.
        commands = [motors.state.get(name, math.nan) * native_pwm_direction(name, cfg)
                    for name in motors.all_thruster_names]
        if not commands or not all(-1.0 <= cmd <= 1.0 for cmd in commands):
            return self._missing("missing_motor_state")
        pwm = [1500.0 if abs(x * 400) <= ESC_DEADBAND_US else 1500.0 + x * 400 for x in commands]
        amps = float(np.interp(pwm, cfg["pwm"], cfg["current_a"]).sum()) + self.aux_w / voltage
        watts = amps * voltage
        if not (math.isfinite(amps) and math.isfinite(watts) and amps >= 0):
            return self._missing("invalid_draw")

        if self.previous:
            last_t, last_a, last_w = self.previous
            hours = (t - last_t) / 3600
            self.ah += (last_a + amps) * 0.5 * hours
            self.wh += (last_w + watts) * 0.5 * hours
        self.previous = (t, amps, watts)
        soc = None
        if self.capacity and self.initial is not None and not self.gap:
            soc = max(0.0, self.initial - self.ah / self.capacity)

        trace = cfg.get("voltage_trace")
        voltage_source = "profile"
        if trace:
            voltage_source = ("esc_trace" if trace.get("voltage_reference") in
                              ("esc_bus", "confirmed_direct_pack") else "unverified_trace")
        return dict(valid=True, source="t200_curve_estimate", voltage_source=voltage_source,
                    voltage_v=float(voltage), current_a=amps, power_w=watts,
                    consumed_ah=None if self.gap else self.ah, consumed_wh=None if self.gap else self.wh,
                    capacity_ah=self.capacity, soc_fraction=soc, aux_w=self.aux_w)

    def _missing(self, reason):
        if self.previous:
            self.gap = True
        return _unavailable(reason)


def update_battery(owner, data, sim_t):
    """Share one estimate across all enabled outputs without using wall time."""
    model = getattr(owner, "_battery_estimate", None)
    owner.battery_state = model.sample(sim_t) if model else _unavailable("no_actuators")
    return owner.battery_state
