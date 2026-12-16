"""Bounded observation work between two consecutive CPU feedback releases."""
import time

import mujoco

from .ros2_dvl_beam_geometry import dvl_beam_geometry_from_mujoco
from .ros2_publish_state import _forward_dvl_device_deliveries
from .sensor_snapshot import _advance_a50
from .zenoh_sensors import _Observation, measurements


class ObservationPhases:
    """Hold one frozen observation. Only the simulator thread advances this state."""

    def __init__(self, owner, wire):
        self.owner = owner
        self.wire = wire
        self.next_phase = None
        self.failed = False

    def capture(self, state, scene, stamp, due):
        """Apply configuration on the capture tick and keep the original clock."""
        if self.failed or self.next_phase is not None:
            raise RuntimeError("Cannot overwrite a pending observation")
        owner = self.owner
        if due or owner._ping360 is not None:
            if scene is not owner.sensor_input.scene or scene.time != stamp:
                raise RuntimeError("Expected a private acoustic scene at capture time")
        self.scene = scene if due or owner._ping360 is not None else None
        self.stamp, self.due = stamp, due
        if due:
            # Gyro and velocity may alias plant buffers. The immutable delivery
            # batches are tied to this snapshot until its A50 model completes.
            self.state = _Observation(state.gyro_bmj.copy(), state.dvl_vel_body_bmj.copy(),
                                      state.imu_sensor_deliveries, state.bar30_sensor_deliveries)
        else:
            # Drain older packets on their original tick. A pending sonar
            # scan has no dependency on these measurements.
            _advance_a50(owner, scene, stamp, state, False)
        self.wire._publish_header(owner, self.wire._inbox.apply_next(owner))
        if not due:
            self._deliver_measurements(state)
        self.next_phase = owner.schedule.ACOUSTIC

    def _deliver_measurements(self, state):
        if self.owner._dvl_device_emulator_enabled:
            _forward_dvl_device_deliveries(self.owner)
        for stream, payload in measurements(self.owner, state):
            self.wire._send(stream, payload)

    def run(self, mask):
        """Execute one release. Repeated timestamps must not consume a phase."""
        if not mask:
            return
        plan = self.owner.schedule
        if mask & plan.FCU:
            if self.next_phase is not None or self.failed:
                raise RuntimeError("Previous observation incomplete at feedback release")
            return
        # An origin reset can drain a batch while its reserved slots are
        # still ahead of the calendar. They stay idle until the next capture.
        if self.next_phase is None:
            return
        if mask != self.next_phase or self.failed:
            raise RuntimeError("Unexpected observation phase")
        # Never retry a partially transmitted batch during exception cleanup.
        self.failed = True
        owner = self.owner
        if (self.due or owner._ping360 is not None) and self.scene.time != self.stamp:
            raise RuntimeError("Observation capture geometry was overwritten")
        if mask == plan.ACOUSTIC:
            if plan.balanced and self.scene is not None:
                journal = getattr(owner, "job_trace", None)
                if journal is not None:
                    started = time.perf_counter()
                mujoco.mj_fwdPosition(owner.model, self.scene)
                if journal is not None:
                    journal.geometry += time.perf_counter() - started
            if self.due:
                self.beams = dvl_beam_geometry_from_mujoco(owner, self.scene)
        # Keep the scan off the A50 beam and model ticks when balancing.
        # Only its computation moves. The private pose and release stay fixed.
        scan_slot = plan.MODEL
        if self.due:
            scan_slot = plan.DELIVER if plan.balanced else plan.ACOUSTIC
        if mask == scan_slot:
            self.ping = (self.wire._sample_ping(owner, self.scene, self.stamp)
                         if owner._ping360 is not None else None)
        if mask == plan.ACOUSTIC:
            self.next_phase = plan.MODEL
        elif mask == plan.MODEL:
            if self.due:
                _advance_a50(owner, self.scene, self.stamp, self.state, True, beams=self.beams)
            self.next_phase = plan.DELIVER
        else:
            if self.due:
                self._deliver_measurements(self.state)
            if self.ping is not None and self.ping.updated:
                self.wire._send_ping(self.ping)
            self.next_phase = self.scene = self.state = self.ping = self.beams = None
        self.failed = False

    def drain(self):
        """Finish the old observation before a rewind, origin reset or shutdown."""
        while self.next_phase is not None and not self.failed:
            self.run(self.next_phase)
