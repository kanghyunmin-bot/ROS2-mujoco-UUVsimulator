"""Electrical estimates are distinct from pack measurements and SITL telemetry."""

import json
import math
from pathlib import Path
from types import SimpleNamespace
import sys

import pytest

ROOT = Path(__file__).resolve().parents[1] / "uuv_mujoco"
sys.path.insert(0, str(ROOT))

from bridge.battery import BatteryEstimate, update_battery
from bridge.ros2_publish_mavros_cache_status import build_battery_status_msg
from sim.physics.thruster_performance_loader import load_thruster_performance_config
from sim.physics.thruster_voltage import measured_voltage_surface, select_supply_voltage


@pytest.fixture
def motors(monkeypatch):
    for key in ("CAPACITY_AH", "INITIAL_SOC", "AUX_W"):
        monkeypatch.delenv("UUV_BATTERY_" + key, raising=False)
    cfg = load_thruster_performance_config(
        ROOT / "config/thruster_performance.json", requested_voltage=16,
        direct=True, include_rpm=True,
    )
    return SimpleNamespace(perf_cfg=cfg, all_thruster_names=["left", "right"],
                           state={"left": 1.0, "right": 0.0})


def test_curve_voltage_direction_and_origin(motors):
    model = BatteryEstimate(motors)
    initial = model.sample(0)
    assert initial["current_a"] == pytest.approx(23.83)
    assert initial["power_w"] == pytest.approx(23.83 * 16)
    assert initial["soc_fraction"] is None
    assert initial["source"] == "t200_curve_estimate"
    assert initial["voltage_source"] == "profile"
    select_supply_voltage(motors.perf_cfg, 15)
    motors.perf_cfg["voltage_trace"] = {"voltage_reference": "esc_bus"}
    interpolated = model.sample(.5)
    assert interpolated["voltage_source"] == "esc_trace"
    assert interpolated["current_a"] == pytest.approx((20.356666666666666 + 23.83) / 2)
    motors.perf_cfg["native_pwm_directions"] = {"left": -1}
    reverse = model.sample(1.0)
    assert reverse["current_a"] == pytest.approx(motors.perf_cfg["current_a"][0])
    assert reverse["current_a"] > 0
    assert reverse["current_a"] != interpolated["current_a"]


def test_charge_energy_pause_reset_and_aux_load(motors, monkeypatch):
    monkeypatch.setenv("UUV_BATTERY_CAPACITY_AH", "10")
    monkeypatch.setenv("UUV_BATTERY_INITIAL_SOC", "0.6")
    monkeypatch.setenv("UUV_BATTERY_AUX_W", "16")
    motors.state["left"] = 0
    model = BatteryEstimate(motors)
    assert model.sample(0)["current_a"] == pytest.approx(1)
    assert model.sample(0)["consumed_ah"] == 0
    row = model.sample(3600)
    assert row["consumed_ah"] == pytest.approx(1)
    assert row["consumed_wh"] == pytest.approx(16)
    assert row["soc_fraction"] == pytest.approx(.5)
    assert model.sample(36000)["soc_fraction"] == 0
    reset = model.sample(0)
    assert reset["consumed_ah"] == 0 and reset["soc_fraction"] == .6


def test_missing_data_prevents_invented_charge(motors):
    model = BatteryEstimate(motors)
    model.sample(0)
    motors.state["left"] = math.nan
    unavailable = model.sample(1)
    assert not unavailable["valid"] and unavailable["current_a"] is None
    json.dumps(unavailable, allow_nan=False)
    motors.state["left"] = 1
    assert model.sample(2)["consumed_ah"] is None
    assert model.sample(0)["consumed_ah"] == 0
    payload = json.loads((ROOT / "config/thruster_performance.json").read_text())
    del payload["curves"][0]["current_a"]
    assert "current_surface" not in measured_voltage_surface(payload)
    del motors.perf_cfg["current_a"]
    assert not model.sample(1)["valid"]


def test_ros_uses_shared_snapshot_and_discharge_sign(motors):
    bridge = SimpleNamespace(BatteryState=lambda: SimpleNamespace(header=SimpleNamespace()))
    assert not update_battery(bridge, None, 0)["valid"]
    empty = build_battery_status_msg(bridge, "stamp")
    assert not empty.present and math.isnan(empty.voltage)
    bridge._battery_estimate = BatteryEstimate(motors)
    state = update_battery(bridge, None, 1)
    msg = build_battery_status_msg(bridge, "stamp")
    assert state is bridge.battery_state
    assert msg.present and msg.current == -state["current_a"]
    assert msg.voltage == state["voltage_v"]
    assert math.isnan(msg.percentage) and math.isnan(msg.charge)
