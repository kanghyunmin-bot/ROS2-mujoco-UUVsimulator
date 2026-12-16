"""Exercise only the isolated localhost Humble/SITL fixture, via its sole Joy publisher."""
import json
import os
from pathlib import Path

from blue_package import check_standard_sitl


def verify(node, rows, stamp):
    """Require a running local test graph before sending the first simulated input."""
    if stamp >= 15.95:
        raise RuntimeError("Parameter or graph validation was late")
    params = json.loads(Path("/out/params.json").read_text())
    check_standard_sitl(params)
    if (params.get("MAV_GCS_SYSID", params.get("SYSID_MYGCS")) != 1 or
            rows["/mavros/state"][-1][3] or rows["/mavros/rc/override"]):
        raise RuntimeError("Unexpected GCS or active controller")
    topics = ("/joy", "/clock", "/mavros/imu/data", "/mavros/rc/override", "/mavros/state", "/mavros/rc/out")
    if node.count_subscribers("/joy") != 1 or any(node.count_publishers(k) != 1 for k in topics):
        raise RuntimeError("Expected one local publisher per topic and a single Joy consumer")
    if any(len(rows[k]) <= 10 for k in ("/mavros/imu/data", "/depth/pose", "/dvl/twist", "/odometry/filtered")):
        raise RuntimeError("The estimator inputs are not ready")
    if ("SITL closed-loop authority: direct MuJoCo command fallback is disabled" not in Path("/out/sim.log").read_text()
            or "127.0.0.1:15802" not in Path("/out/sub.log").read_text()
            or os.environ["ROS_LOCALHOST_ONLY"] != "1" or os.environ["ROS_DOMAIN_ID"] != "112"):
        raise RuntimeError("Missing isolated SITL fixture")


def command(t, window):
    """Return the bounded simulated Joy sample, including deliberate radio silence."""
    if 36 <= t < 40.8:
        return None
    axes, buttons = [0.] * 8, [0] * 12
    end = 14 + window
    if 16 <= t < 16.25 or 41.5 <= t < 41.75:
        buttons[4] = buttons[5] = 1
    if end <= t < end + .3:
        buttons[4] = 1
    if 15 <= t < 15.25:
        axes[7] = 1.
    for a, b, axis, value in ((18, 19.5, 1, .45), (22, 23.5, 0, .45), (26, 27.5, 3, -.45),
                              (30, 31.5, 2, .45), (35, 36, 1, .28), (43, 44, 1, -.35)):
        if a <= t < b:
            axes[axis] = value
    if 46 <= t < end - 1:
        cycle, phase = divmod(t - 46, 4)
        if phase < 1.4:
            axes[(1, 0, 2, 3)[(int(cycle) // 2) % 4]] = .22 if cycle % 2 == 0 else -.22
    return axes, buttons


def joystick(node):
    from sensor_msgs.msg import Joy

    pub = node.create_publisher(Joy, "/joy", 10)
    last, checked = -1., False
    window = int(os.environ["WINDOW"])

    def drive(rows):
        nonlocal last, checked
        if not rows["/clock"]:
            return
        t = rows["/clock"][-1][0] / 1e9
        if t < 14 or t - last < .035:
            return
        last = t
        if not checked:
            if not Path("/out/params.json").exists() or not rows["/mavros/state"] or not rows["/mavros/state"][-1][2]:
                return
            verify(node, rows, t)
            checked = True
            print("Local fixture validated at", t, flush=True)
        sample = command(t, window)
        if sample is not None:
            pub.publish(Joy(axes=sample[0], buttons=sample[1]))

    return drive


if __name__ == "__main__":
    from blue_package_probe import observe

    observe(stimulus=joystick)
