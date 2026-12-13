"""Local ArduSub MAVLink client using the native MAVSDK Python bindings."""

from contextlib import contextmanager
import json
import math
import threading
import time


class ArduSub:
    """Observe FCU telemetry and submit manual input without importing ROS."""

    def __init__(self, system):
        from mavsdk.plugins.manual_control import ManualControl
        from mavsdk.plugins.mavlink_direct import MavlinkDirect

        self.system = system
        self._sysid = system.get_system_id()
        self._direct = MavlinkDirect(system)
        self._manual = ManualControl(system)
        self._plant_socket = None
        self._packets = {}
        self._changed = threading.Condition()

    def _receive(self, packet, _user_data):
        if packet.system_id != self._sysid or packet.component_id != 1:
            return
        with self._changed:
            self._packets[packet.message_name] = (time.monotonic(), json.loads(packet.fields_json))
            if packet.message_name == "HEARTBEAT" and getattr(self, "_plant_socket", None) is not None:
                from .bridge.plant_link import forward_heartbeat
                timestamp, fields = self._packets["HEARTBEAT"]
                forward_heartbeat(self._plant_socket, fields, timestamp)
            self._changed.notify_all()

    def read(self, message, timeout=5.0, max_age=3.0):
        """Return a recent HEARTBEAT, ATTITUDE, RC_CHANNELS or SERVO_OUTPUT_RAW packet."""
        with self._changed:
            def fresh():
                return (message in self._packets and
                        time.monotonic() - self._packets[message][0] <= max_age)

            if not self._changed.wait_for(fresh, timeout):
                raise TimeoutError(f"No recent ArduSub {message} on the local MAVSDK link")
            return self._packets[message][1].copy()

    def manual(self, x, y, z, r):
        """Send one MANUAL_CONTROL sample. Neutral is (0, 0, 0.5, 0)."""
        if not all(-1 <= v <= 1 for v in (x, y, r)) or not 0 <= z <= 1:
            raise ValueError("x/y/r must be in [-1,1] and z in [0,1]")
        self.read("HEARTBEAT", timeout=0)
        return self._manual.set_manual_control_input(x, y, z, r)

    def manual_with_roll(self, x, y, z, r, roll):
        """Send a local ArduSub MANUAL_CONTROL with the optional roll extension."""
        from mavsdk.plugins.mavlink_direct import MavlinkMessage

        if not all(-1 <= v <= 1 for v in (x, y, r, roll)) or not 0 <= z <= 1:
            raise ValueError("Invalid manual axes")
        self.read("HEARTBEAT", timeout=0)
        # ArduSub consumes the t extension as a PWM offset from 1500 us.
        fields = dict(target=self._sysid, x=round(1000*x), y=round(1000*y),
                      z=round(1000*z), r=round(1000*r), buttons=0,
                      enabled_extensions=2, t=round(400*roll))
        return self._direct.send_message(MavlinkMessage(
            message_name="MANUAL_CONTROL", target_system_id=self._sysid, target_component_id=1,
            fields_json=json.dumps(fields)))

    def check_link(self):
        """Require the FCU to acknowledge a read-only request for AUTOPILOT_VERSION."""
        from mavsdk.plugins.mavlink_direct import MavlinkMessage

        # MAV_CMD_REQUEST_MESSAGE (512), AUTOPILOT_VERSION (148).
        request = MavlinkMessage(
            message_name="COMMAND_LONG", target_system_id=self._sysid, target_component_id=1,
            fields_json=json.dumps(dict(command=512, param1=148, target_system=self._sysid,
                                        target_component=1)),
        )
        reply = self._direct.send_command(request)
        ack = json.loads(reply.fields_json)
        if (reply.message_name != "COMMAND_ACK" or reply.system_id != self._sysid
                or reply.component_id != 1 or ack.get("command") != 512 or ack.get("result") != 0):
            raise RuntimeError(f"ArduSub did not accept the version request: {ack}")
        return ack


@contextmanager
def connect_ardusub(port=14540, timeout=10.0):
    """Open a loopback-only MAVSDK endpoint, validate ArduSub and own its resources."""
    from mavsdk import Configuration, ConnectionResult, Mavsdk

    if not 1 <= port <= 65535 or not math.isfinite(timeout) or timeout <= 0:
        raise ValueError("Expected a valid UDP port and positive connection timeout")
    config = Configuration.create_manual(255, 190, True)
    with Mavsdk(config) as sdk:
        result = sdk.add_any_connection(f"udpin://127.0.0.1:{port}")
        if result != ConnectionResult.SUCCESS:
            raise ConnectionError(f"Cannot open MAVSDK UDP {port}: {result.name}")
        system = sdk.first_autopilot(timeout)
        if system is None:
            raise TimeoutError(f"No ArduSub heartbeat on 127.0.0.1:{port}")
        sub = ArduSub(system)
        handles = []
        try:
            for name in ("HEARTBEAT", "ATTITUDE", "RC_CHANNELS", "SERVO_OUTPUT_RAW"):
                handles.append(sub._direct.subscribe_message(name, sub._receive))
            identity = sub.read("HEARTBEAT", timeout=timeout)
            # MAV_TYPE_SUBMARINE and MAV_AUTOPILOT_ARDUPILOTMEGA.
            if (identity.get("type"), identity.get("autopilot")) != (12, 3):
                raise ConnectionError("The discovered autopilot is not ArduSub")
            yield sub
        finally:
            for handle in handles:
                sub._direct.unsubscribe_message(handle)
