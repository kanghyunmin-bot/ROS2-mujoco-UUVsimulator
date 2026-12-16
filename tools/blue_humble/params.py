"""Read every indexed parameter from the local ArduSub SITL endpoint before testing."""
import json
from pathlib import Path
import sys
import time

from pymavlink import mavutil


def collect(link, folder):
    heartbeat = link.wait_heartbeat(timeout=12)
    if not heartbeat or heartbeat.type != 12:
        raise RuntimeError("Missing local ArduSub heartbeat")
    target = heartbeat.get_srcSystem(), heartbeat.get_srcComponent()
    link.mav.param_request_list_send(*target)
    deadline = time.monotonic() + 28
    retry = time.monotonic() + 1.2
    params = {}
    count = None
    while time.monotonic() < deadline:
        if time.monotonic() > retry:
            retry = time.monotonic() + 1.2
            if count is None:
                link.mav.param_request_list_send(*target)
            elif len(params) > count - 60:
                for index in sorted(set(range(count)) - params.keys())[:25]:
                    link.mav.param_request_read_send(*target, b"", index)
        packet = link.recv_match(type="PARAM_VALUE", blocking=True, timeout=.1)
        if not packet or packet.param_index == 65535:
            continue
        if (packet.get_srcSystem(), packet.get_srcComponent()) != target:
            raise RuntimeError("Unexpected parameter source")
        if count is None:
            count = packet.param_count
        if packet.param_count != count or not 0 <= packet.param_index < count:
            raise ValueError("Parameter export changed during capture")
        params[packet.param_index] = (packet.param_id, packet.param_value)
        if len(params) == count:
            values = dict(params.values())
            if len(values) != count:
                raise ValueError("Duplicate parameter names")
            temporary = folder / "params.partial"
            temporary.write_text(json.dumps(values, sort_keys=True, indent=2, allow_nan=False))
            temporary.rename(folder / "params.json")
            print(f"Captured {count} indexed parameters")
            return
    raise TimeoutError(f"Incomplete parameter export ({len(params)} of {count})")


if __name__ == "__main__":
    collect(mavutil.mavlink_connection("udpin:127.0.0.1:15622", source_system=253), Path(sys.argv[1]))
