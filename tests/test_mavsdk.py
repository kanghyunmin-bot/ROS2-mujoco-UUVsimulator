"""MAVSDK and optional ROS boundaries, without hardware or network services."""

import builtins
from types import SimpleNamespace
import threading
from unittest.mock import Mock

import pytest

from bridge.ros2_bridge_import_messages import _mavros_types
from sim.runtime.cli_ros2 import add_ros2_args
from uuv_mujoco import sitl
from uuv_mujoco.mavsdk_client import ArduSub


def test_ros_sensor_mode_skips_mavros(monkeypatch):
    real_import = builtins.__import__

    def blocked(name, *args, **kwargs):
        if name.startswith("mavros_msgs"):
            raise ImportError(name)
        return real_import(name, *args, **kwargs)

    monkeypatch.setattr(builtins, "__import__", blocked)
    assert not any(_mavros_types(False).values())
    with pytest.raises(RuntimeError, match="requires mavros_msgs"):
        _mavros_types(True)


def test_mavros_adapters_are_explicit_and_exclusive():
    import argparse

    parser = argparse.ArgumentParser()
    add_ros2_args(parser)
    assert not parser.parse_args(["--ros2"]).ros2_mavros_compat
    assert parser.parse_args(["--ros2-mavros-compat"]).ros2_mavros_compat
    with pytest.raises(SystemExit):
        parser.parse_args(["--ros2-mavros-compat", "--ros2-real-pkg-compat"])


def test_commands_require_fresh_fcu_heartbeat():
    client = ArduSub.__new__(ArduSub)
    client._changed = threading.Condition()
    client._packets = {}
    client._sysid = 1
    client._manual = Mock()
    packet = SimpleNamespace(message_name="HEARTBEAT", system_id=2, component_id=1, fields_json='{"type":12}')
    client._receive(packet, None)
    with pytest.raises(TimeoutError):
        client.manual(0, 0, 0.5, 0)
    packet.system_id = 1
    client._receive(packet, None)
    for bad in [(0, 0, -1, 0), (2, 0, .5, 0), (0, float("nan"), .5, 0)]:
        with pytest.raises(ValueError):
            client.manual(*bad)
    client.manual(0, 0, 0.5, 0)
    client._manual.set_manual_control_input.assert_called_once_with(0, 0, 0.5, 0)
    with pytest.raises(TimeoutError):
        client.read("HEARTBEAT", timeout=0, max_age=0)


@pytest.mark.parametrize("ports", [(9002, 9002), (9003, 9002), (14540, 65535)])
def test_conflicting_ports_rejected_before_startup(ports):
    with pytest.raises(ValueError):
        sitl._ports(*ports)


def test_start_failure_releases_both_processes(tmp_path, monkeypatch):
    for name in ("build/sitl/bin/ardusub", "Tools/autotest/default_params/sub.parm"):
        path = tmp_path / name
        path.parent.mkdir(parents=True)
        path.touch()
    monkeypatch.setattr(sitl, "ROOT", tmp_path)
    monkeypatch.setattr(sitl, "find_spec", lambda name: True)
    monkeypatch.setattr(sitl, "_ports", Mock())
    processes = [Mock(name="ardusub"), Mock(name="mujoco")]
    popen = Mock(side_effect=processes)
    monkeypatch.setattr(sitl.subprocess, "Popen", popen)
    stopped = Mock()
    monkeypatch.setattr(sitl, "_stop", stopped)
    monkeypatch.setattr(sitl, "connect_ardusub", Mock(side_effect=TimeoutError()))
    with pytest.raises(TimeoutError):
        with sitl.simulation(tmp_path):
            pytest.fail("Simulation continued after failed connection")
    assert [c.args[0] for c in stopped.call_args_list] == processes[::-1]
    args = popen.call_args_list[1].args[0]
    assert "--ros2" not in args
    assert args[args.index("--sitl-mavlink-endpoint") + 1] == "none"
    firmware = popen.call_args_list[0].args[0]
    assert [arg for arg in firmware if arg.startswith("--home")] == [
        "--home=-35.363262,149.165237,0,353"
    ]
