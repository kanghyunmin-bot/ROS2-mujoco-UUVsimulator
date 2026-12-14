"""Native sensor measurements, time, energy estimates and Ping360 settings."""
import json
import math
import time
import struct
import numpy as np

from .ros2_publish_ping360_sample_cache import submerged_profile
from .ping360_inbox import PingConfigInbox


def measurements(owner, state):
    """Yield only delivered IMU, pressure and four-beam DVL measurements."""
    for stream, packets in (
        ("imu", state.imu_sensor_deliveries),
        ("bar30", state.bar30_sensor_deliveries),
        ("dvl", owner._dvl_sensor_new_deliveries),
    ):
        for packet in packets:
            sample = packet.sample
            payload = dict(capture_s=float(packet.capture_time_s), arrival_s=float(packet.arrival_time_s))
            if stream == "imu":
                payload.update(gyro_rad_s=list(map(float, sample.angular_velocity_rad_s)),
                               accel_m_s2=list(map(float, sample.linear_acceleration_mps2)))
            elif stream == "bar30":
                payload["pressure_pa"] = float(sample.measured_pressure_pa)
            else:
                velocity = sample.measured_velocity_frd_mps
                valid = bool(sample.velocity_valid and velocity is not None
                             and len(velocity) == 3 and np.isfinite(velocity).all())
                alt = sample.altitude_estimate_m
                payload.update(valid=valid, velocity_frd_m_s=list(map(float, velocity)) if valid else None,
                               altitude_m=float(alt) if valid and alt is not None and math.isfinite(alt) else None)
            yield stream, payload


class SensorPublisher:
    """Local TCP peer. No router, DDS, ROS installation or multicast required."""

    def __init__(self, owner, port):
        import zenoh

        if not 0 < port < 65536:
            raise ValueError("Invalid Zenoh port")
        if not all((owner._imu_sensor_model_enabled, owner._bar30_sensor_model_enabled,
                    owner._dvl_sensor_model_enabled, owner._dvl_site_id >= 0,
                    getattr(owner, "sensor_input", None) is not None)):
            raise ValueError("Native sensors require modeled IMU, Bar30 and site-mounted A50")
        if owner._ping360 is not None and not owner._ping360.active:
            raise ValueError("Enabled Ping360 has no sensor site")
        config = zenoh.Config()
        config.insert_json5("listen/endpoints", json.dumps([f"tcp/127.0.0.1:{port}"]))
        config.insert_json5("scouting/multicast/enabled", "false")
        self.session = zenoh.open(config)
        self.count = dict.fromkeys(("imu", "bar30", "dvl", "ping360"), 0)
        self.count.update(dict.fromkeys(("clock", "battery", "ack/ping360"), 0))
        self._pending_ping = None
        self._battery_due_ns = 0
        self._epoch = -1
        self._inbox = PingConfigInbox()
        try:
            self.pub = {k: self.session.declare_publisher("uuv/bluerov2/" + k) for k in self.count}
            self._config_sub = self.session.declare_subscriber(
                "uuv/bluerov2/config/ping360", self._inbox.receive)
        except Exception:
            self.session.close()
            raise
        print(f"[zenoh] tcp/127.0.0.1:{port} uuv/bluerov2/*", flush=True)

    def _send(self, stream, payload):
        payload["seq"] = self.count[stream]
        raw = json.dumps(payload, allow_nan=False, separators=(",", ":")).encode()
        # A local monotonic timestamp travels outside the public sensor schema.
        self.pub[stream].put(raw, attachment=struct.pack("!Q", time.monotonic_ns()))
        self.count[stream] += 1

    def publish(self, owner, state, data, general_due):
        """Publish delivered observations and update time, power and sonar on sensor ticks."""
        if general_due:
            clock = owner.simulation_clock
            self._send("clock", clock.packet())
            if clock.epoch != self._epoch or clock.sim_ns >= self._battery_due_ns:
                self._epoch = clock.epoch
                self._battery_due_ns = clock.sim_ns + 1_000_000_000
                self._send("battery", {**clock.packet(), **owner.battery_state})
            ack = self._inbox.apply_next(owner)
            if ack is not None:
                self._send("ack/ping360", {**clock.packet(), **ack})
        for stream, payload in measurements(owner, state):
            self._send(stream, payload)
        if general_due and owner._ping360 is not None:
            if (getattr(owner, "enable_sitl", False) and not owner._enable_ros
                    and not owner._dvl_device_emulator_enabled and data is owner.sensor_input.scene):
                # The private acoustic scene is frozen until the next sensor
                # tick. Spread the ray fan over the next physics tick without
                # changing its capture pose, settings, or simulated timestamp.
                self._pending_ping = (owner, data, float(data.time))
            else:
                self._ping(owner, data, float(data.time))

    def _ping(self, owner, data, stamp):
        if data.time != stamp:
            raise RuntimeError("Ping360 capture geometry was overwritten")
        sample = submerged_profile(owner, data, stamp)
        if sample is not None and sample.updated:
            self._send("ping360", dict(capture_s=float(sample.sim_time_s),
                       angle_grad=int(sample.angle_grad), profile=sample.profile.tolist()))

    def _flush_ping(self):
        """Consume the previous private scene before any update or clock rewind."""
        if self._pending_ping is not None:
            pending, self._pending_ping = self._pending_ping, None
            self._ping(*pending)

    def close(self):
        """Finish any pending capture and close the local peer."""
        self._flush_ping()
        self.session.close()
        print("[zenoh] sent", self.count, flush=True)
