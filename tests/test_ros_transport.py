"""Exercise middleware selection without a ROS installation or network access."""

from contextlib import nullcontext
from pathlib import Path
import sys
from types import SimpleNamespace
from unittest.mock import Mock

import pytest


@pytest.fixture
def transport(monkeypatch):
    monkeypatch.syspath_prepend(str(Path(__file__).resolve().parents[1] / "uuv_mujoco"))
    from sim.runtime import ros_transport

    monkeypatch.setenv("RMW_IMPLEMENTATION", "")
    monkeypatch.delenv("RMW_IMPLEMENTATION")
    monkeypatch.delenv("UUV_ZENOH_ROUTER", raising=False)
    monkeypatch.setitem(sys.modules, "ament_index_python.packages",
                        SimpleNamespace(get_package_prefix=lambda pkg: "/opt/ros/jazzy"))
    return ros_transport


def fake_rmw(monkeypatch, name):
    monkeypatch.setitem(sys.modules, "rclpy.utilities",
                        SimpleNamespace(get_rmw_implementation_identifier=lambda: name))


def test_native_does_not_require_ros(transport, monkeypatch):
    monkeypatch.setitem(sys.modules, "rclpy.utilities", None)
    with transport.ros_transport(False):
        assert "RMW_IMPLEMENTATION" not in transport.os.environ


def test_default_router_cleanup_on_error(transport, monkeypatch):
    fake_rmw(monkeypatch, "rmw_zenoh_cpp")
    monkeypatch.setattr(transport, "_listening", Mock(side_effect=[False, True]))
    popen = Mock()
    popen.return_value.poll.return_value = None
    monkeypatch.setattr(transport.subprocess, "Popen", popen)
    with pytest.raises(ValueError):
        with transport.ros_transport(True):
            assert transport.os.environ["RMW_IMPLEMENTATION"] == "rmw_zenoh_cpp"
            raise ValueError("simulation failed")
    assert "127.0.0.1:7447" in popen.call_args.kwargs["env"]["ZENOH_CONFIG_OVERRIDE"]
    popen.return_value.terminate.assert_called_once()
    popen.return_value.wait.assert_called_once()


@pytest.mark.parametrize("rmw,external", [("rmw_fastrtps_cpp", False), ("rmw_zenoh_cpp", True)])
def test_unmanaged_transport(transport, monkeypatch, rmw, external):
    fake_rmw(monkeypatch, rmw)
    monkeypatch.setenv("RMW_IMPLEMENTATION", rmw)
    if external:
        monkeypatch.setenv("UUV_ZENOH_ROUTER", "external")
    router = Mock(return_value=nullcontext())
    monkeypatch.setattr(transport, "_local_router", router)
    with transport.ros_transport(True):
        router.assert_not_called()


def test_existing_router_kept(transport, monkeypatch):
    fake_rmw(monkeypatch, "rmw_zenoh_cpp")
    monkeypatch.setattr(transport, "_listening", lambda: True)
    popen = Mock()
    monkeypatch.setattr(transport.subprocess, "Popen", popen)
    with transport.ros_transport(True):
        pass
    popen.assert_not_called()


def test_refuse_silent_fallback(transport, monkeypatch):
    fake_rmw(monkeypatch, "rmw_fastrtps_cpp")
    with pytest.raises(RuntimeError, match="Requested RMW"):
        with transport.ros_transport(True):
            pytest.fail("unexpected DDS fallback")
