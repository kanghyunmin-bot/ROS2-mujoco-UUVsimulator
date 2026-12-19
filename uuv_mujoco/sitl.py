"""Run BlueROV2, ArduSub SITL and MAVSDK without a ROS installation."""

import argparse
from importlib.util import find_spec
from contextlib import contextmanager, ExitStack
import os
from pathlib import Path
import signal
import socket
import subprocess
import sys
import tempfile
import time

from .mavsdk_client import connect_ardusub

ROOT = Path(__file__).resolve().parents[1]


def _stop(process, *, group=False):
    if process.poll() is not None:
        return
    if group:
        # The ROS wrapper can start its own local router in this process group.
        os.killpg(process.pid, signal.SIGINT)
    else:
        process.terminate()
    try:
        process.wait(timeout=4)
    except subprocess.TimeoutExpired:
        if group:
            os.killpg(process.pid, signal.SIGKILL)
        else:
            process.kill()
        process.wait()


def _ports(sdk_port, sim_port):
    ports = (sdk_port, sim_port, sim_port + 1)
    if len(set(ports)) != 3 or not all(1 <= n <= 65535 for n in ports):
        raise ValueError("MAVSDK and the two JSON ports must be valid and distinct")
    for port in ports:
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
            try:
                sock.bind(("127.0.0.1", port))
            except OSError as exc:
                raise RuntimeError(f"UDP {port} is already in use") from exc


def _session_options(sim_args, ros2):
    """Split managed flags from simulator flags, including custom Zenoh ports."""
    parser = argparse.ArgumentParser(add_help=False, allow_abbrev=False, exit_on_error=False)
    parser.add_argument("--sitl-instance", type=int, default=72)
    parser.add_argument("--zenoh", action="store_true")
    parser.add_argument("--zenoh-port", type=int, default=7448)
    parser.add_argument("--zenoh-manual", action="store_true")
    options, forwarded = parser.parse_known_args(sim_args)
    if not 0 <= options.sitl_instance <= 255:
        raise ValueError("--sitl-instance must be in [0,255]")
    if options.zenoh_manual and not options.zenoh:
        raise ValueError("--zenoh-manual requires --zenoh")
    if options.zenoh:
        if ros2 or "--ros2" in forwarded:
            raise ValueError("Select --zenoh or --ros2")
        if not 1 <= options.zenoh_port <= 65535:
            raise ValueError("Invalid --zenoh-port")
        forwarded.extend(["--zenoh", "--zenoh-port", str(options.zenoh_port)])
    from .physics.engines import DEFAULT_ENGINE, ENGINES, _use_cuda_graph
    device_parser = argparse.ArgumentParser(add_help=False, allow_abbrev=False, exit_on_error=False)
    device_parser.add_argument("--engine", choices=ENGINES, default=DEFAULT_ENGINE)
    device_parser.add_argument("--device", choices=("cpu", "cuda"), default="cpu")
    device_parser.add_argument("--cuda-graph", action=argparse.BooleanOptionalAction, default=None)
    selected, _ = device_parser.parse_known_args(forwarded)
    options.engine = selected.engine
    options.device = selected.device
    options.cuda_graph = _use_cuda_graph(selected.engine, selected.device, selected.cuda_graph)
    return options, forwarded


@contextmanager
def simulation(ardupilot_root, *, sdk_port=14540, sim_port=9002, ros2=False,
               qgc=False, sim_args=()):
    """Yield a MAVSDK client and MuJoCo process for one local SITL run.

    In sim_args, --zenoh adds MAVSDK heartbeat telemetry to the sensor peer.
    Add --zenoh-manual only for same-host manual control. For parallel runs
    assign unique --sitl-instance, --zenoh-port, sdk_port and sim_port values.
    """
    options, sim_args = _session_options(sim_args, ros2)
    if find_spec("mavsdk") is None:
        raise RuntimeError("Install the native MAVSDK bindings with make sitl-setup")
    root = Path(ardupilot_root).expanduser().resolve()
    binary = root / "build/sitl/bin/ardusub"
    defaults = root / "Tools/autotest/default_params/sub.parm"
    if not binary.is_file() or not defaults.is_file():
        raise FileNotFoundError(f"Expected {binary} and {defaults}")
    for arg in sim_args:
        if arg != "--sitl-mixer" and arg.startswith(("--sitl", "--unpaced", "--ros2-mavros-compat", "--ros2-real-pkg-compat")):
            raise ValueError(f"{arg} conflicts with the managed MAVSDK session")
    _ports(sdk_port, sim_port)
    if qgc and 14550 in (sim_port, sim_port + 1, sdk_port):
        raise ValueError("UDP 14550 is reserved for QGroundControl")
    logs = ROOT / "logs" / "sitl"
    logs.mkdir(parents=True, exist_ok=True)
    work = Path(tempfile.mkdtemp(dir=logs, prefix="session-"))
    print(f"[sitl] firmware logs: {work}", flush=True)
    with ExitStack() as cleanup:
        log = cleanup.enter_context((work / "ardusub.log").open("w"))
        fcu = subprocess.Popen([
            str(binary), "-I", str(options.sitl_instance), "--model", "JSON",
            # Keep the default horizontal site and heading but put the water surface at MSL.
            "--home=-35.363262,149.165237,0,353", "--sim-address", "127.0.0.1",
            "--sim-port-out", str(sim_port), "--sim-port-in", str(sim_port + 1),
            f"--serial0=udpclient:127.0.0.1:{sdk_port}",
            "--serial1=udpclient:127.0.0.1:14550" if qgc else "--serial1=none",
            "--serial2=none", "--defaults", str(defaults),
        ], cwd=work, stdout=log, stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL)
        cleanup.callback(_stop, fcu)
        runner = (["bash", "ros2/run.bash"] if ros2 else
                  [sys.executable, "uuv_mujoco/run_uuv_mujoco.py"])
        # Keep JSON PWM distinct from the FCU heartbeat used to accept it.
        parent, child = socket.socketpair(socket.AF_UNIX, socket.SOCK_DGRAM)
        cleanup.callback(parent.close)
        cleanup.callback(child.close)
        parent.setblocking(False)
        render = "--render-frames" in sim_args
        sim_args = [a for a in sim_args if a != "--render-frames"]
        sim = subprocess.Popen([
            *runner, "--sitl", "--sitl-ip", "127.0.0.1", "--sitl-port", str(sim_port),
            "--sitl-send-port", str(sim_port + 1), "--sitl-mavlink-endpoint", "none",
            "--ros2-sensor-hz", "100", "--thruster-loop-hz", "100", *sim_args,
        ], cwd=ROOT, start_new_session=True, pass_fds=(child.fileno(),),
           env=dict(os.environ, UUV_LOCAL_PLANT_FD=str(child.fileno()),
                    UUV_LOCAL_RENDER=str(int(render))))
        child.close()
        cleanup.callback(_stop, sim, group=True)
        # A cold CPU import can also exceed the standalone 10 s link timeout.
        connection = connect_ardusub(sdk_port, timeout=60.) if options.engine == "newton-mujoco" else connect_ardusub(sdk_port)
        sub = cleanup.enter_context(connection)
        sub._plant_socket = parent
        if fcu.poll() is not None or sim.poll() is not None:
            raise RuntimeError(f"Startup failed, check {work}/ardusub.log and simulator output")
        if options.zenoh:
            from .zenoh_vehicle import vehicle_link
            cleanup.enter_context(vehicle_link(sub, options.zenoh_port, manual=options.zenoh_manual))
        yield sub, sim


def main():
    """Launch the managed local simulator or run a finite link check."""
    parser = argparse.ArgumentParser(
        description=__doc__, allow_abbrev=False,
        epilog="Additional flags: --sitl-instance N (72), --zenoh [--zenoh-port N (7448)] "
               "[--zenoh-manual (local manual input, disabled by default)]",
    )
    parser.add_argument("--ardupilot-root", default=os.environ.get("ARDUPILOT_ROOT"))
    parser.add_argument("--sdk-port", type=int, default=14540)
    parser.add_argument("--sim-port", type=int, default=9002)
    parser.add_argument("--ros2", action="store_true", help="Add the optional ROS sensor bridge")
    parser.add_argument("--qgc", action="store_true", help="Also route telemetry to localhost UDP 14550")
    parser.add_argument("--check", action="store_true", help="Check telemetry and command ACK, then exit")
    args, extra = parser.parse_known_args()
    if not args.ardupilot_root:
        parser.error("Set ARDUPILOT_ROOT to the local ArduPilot directory containing build/sitl/bin/ardusub")
    if args.check and "--zenoh-manual" in extra:
        parser.error("--check does not accept manual input")
    if args.check and "--headless" not in extra:
        extra.append("--headless")
    with simulation(args.ardupilot_root, sdk_port=args.sdk_port, sim_port=args.sim_port,
                    ros2=args.ros2, qgc=args.qgc, sim_args=extra) as (sub, sim):
        status = sub.read("HEARTBEAT")
        print(f"[mavsdk] ArduSub system={sub.system.get_system_id()} "
              f"mode={status['custom_mode']} armed={bool(status['base_mode'] & 128)}", flush=True)
        if args.check:
            sub.read("ATTITUDE")
            servos = sub.read("SERVO_OUTPUT_RAW")
            sub.check_link()
            if sim.poll() is not None:
                raise RuntimeError("MuJoCo exited before the MAVSDK check completed")
            print(f"[mavsdk] ATTITUDE, servo1={servos['servo1_raw']}, COMMAND_ACK=ACCEPTED", flush=True)
            return
        while sim.poll() is None:
            if not sub.system.is_connected():
                raise ConnectionError("ArduSub connection lost")
            time.sleep(0.25)
        if sim.returncode:
            raise SystemExit(sim.returncode)


if __name__ == "__main__":
    def _interrupt(*_):
        raise KeyboardInterrupt

    signal.signal(signal.SIGTERM, _interrupt)
    try:
        main()
    except KeyboardInterrupt:
        pass
