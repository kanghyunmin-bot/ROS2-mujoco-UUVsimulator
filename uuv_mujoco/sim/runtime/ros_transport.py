"""Select the ROS 2 middleware without importing ROS for native runs."""

from contextlib import contextmanager
import os
from pathlib import Path
import socket
import subprocess
import time


def _listening():
    with socket.socket() as sock:
        sock.settimeout(0.1)
        return sock.connect_ex(("127.0.0.1", 7447)) == 0


def _router_environment():
    # A router has its own endpoints. Never copy the node's connect/listen settings.
    settings = ['listen/endpoints=["tcp/127.0.0.1:7447"]']
    for item in os.getenv("ZENOH_CONFIG_OVERRIDE", "").split(";"):
        if item.strip() in ("transport/shared_memory/enabled=true",
                            "transport/shared_memory/enabled=false"):
            settings.append(item.strip())
    return dict(os.environ, ZENOH_CONFIG_OVERRIDE=";".join(settings))


@contextmanager
def _local_router():
    from ament_index_python.packages import get_package_prefix

    if _listening():
        print("[ros2] reusing listener on 127.0.0.1:7447", flush=True)
        yield
        return

    binary = Path(get_package_prefix("rmw_zenoh_cpp")) / "lib/rmw_zenoh_cpp/rmw_zenohd"
    router = subprocess.Popen([binary], env=_router_environment())
    try:
        deadline = time.monotonic() + 5
        while not _listening():
            if router.poll() is not None or time.monotonic() >= deadline:
                raise RuntimeError("Cannot start rmw_zenohd on 127.0.0.1:7447")
            time.sleep(0.05)
        print(f"[ros2] local rmw_zenohd pid={router.pid}", flush=True)
        yield
    finally:
        if router.poll() is None:
            router.terminate()
            try:
                router.wait(timeout=3)
            except subprocess.TimeoutExpired:
                router.kill()
                router.wait()


@contextmanager
def ros_transport(enabled):
    """Require the selected RMW and only stop a router started by this run."""
    if not enabled:
        yield
        return

    requested = os.environ.setdefault("RMW_IMPLEMENTATION", "rmw_zenoh_cpp")
    from rclpy.utilities import get_rmw_implementation_identifier

    actual = get_rmw_implementation_identifier()
    if actual != requested:
        raise RuntimeError(f"Requested RMW {requested}, loaded {actual}")
    print(f"[ros2] loaded {actual}", flush=True)
    if actual != "rmw_zenoh_cpp" or os.getenv("UUV_ZENOH_ROUTER") == "external":
        yield
        return

    print(f"[ros2] Zenoh SHM requested={'transport/shared_memory/enabled=true' in os.getenv('ZENOH_CONFIG_OVERRIDE', '').split(';')}", flush=True)
    with _local_router():
        yield
