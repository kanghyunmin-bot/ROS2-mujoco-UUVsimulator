"""Exercise the sustained station scenario using a simulated control WebSocket."""
import json
from types import SimpleNamespace

import pytest

from tools import check_station


class FakeClock:
    def __init__(self):
        self.now = 100.

    def __call__(self):
        return self.now


class FakeStation:
    def __init__(self, clock, *, freeze_pwm=False, freeze_stamp=False, lose_control=False):
        self.clock = clock
        self.freeze_pwm = freeze_pwm
        self.freeze_stamp = freeze_stamp
        self.lose_control = lose_control
        self.mode = "Ready"
        self.seq = 0
        self.sent = []
        self.last_axes = [0.] * 4
        self.stamp = clock.now
        self.last_pwm = [1500] * 6

    def send(self, message):
        row = json.loads(message)
        self.sent.append(row)
        if row["action"] == "Manual":
            self.mode = "Manual"
        elif row["action"] == "Stop":
            self.mode = "Ready"
        elif row["action"] == "sticks":
            self.last_axes = row["axes"]
            self.seq += 1

    def recv(self, timeout):
        self.clock.now += .05
        if not self.freeze_stamp:
            self.stamp = self.clock.now
        armed = self.mode == "Manual"
        if self.lose_control and self.seq:
            self.mode = "Ready"
            armed = False
        if not self.freeze_pwm:
            self.last_pwm = [1500 + round(400 * self.last_axes[i % 4]) for i in range(6)]
        return json.dumps(dict(engine="mujoco", phase=self.mode, status="Ready", online=True,
                               armed=armed, enabled=True, mine=armed, stamp=self.stamp,
                               pwm=self.last_pwm, force=[0.] * 6, input_seq=self.seq,
                               sensor_seq=[int(self.clock.now * 20)] * 4))


def run_station(monkeypatch, **kwargs):
    clock = FakeClock()
    monkeypatch.setattr(check_station, "monotonic", clock)
    ws = FakeStation(clock, **kwargs)
    args = SimpleNamespace(engine="mujoco", observe=False, motion=False, dynamic=True, seconds=1.)
    report = {}
    return ws, args, report, [(clock.now, 0, 0, 0)]


def test_dynamic_refreshes_changing_commands_then_confirms_neutral_and_disarms(monkeypatch):
    ws, args, report, clock = run_station(monkeypatch)
    check_station.test(ws, args, report, clock)
    dynamic = report["dynamic"]
    assert dynamic["elapsed_s"] >= 1.
    assert dynamic["samples"] >= 2 and dynamic["pwm_changes"] > 0
    assert dynamic["last_input_seq"] > dynamic["first_input_seq"]
    assert dynamic["last_panel_stamp"] > dynamic["first_panel_stamp"]
    assert dynamic["neutral_pwm"] == [1500] * 6
    assert report["manual_disarmed"] and not report["end_armed"]
    sticks = [item for item in ws.sent if item["action"] == "sticks"]
    assert len(sticks) >= dynamic["samples"]
    assert all(max(map(abs, item["axes"])) <= .25 for item in sticks)
    assert len({tuple(item["axes"]) for item in sticks}) > 2
    assert ws.sent[-2]["axes"] == [0.] * 4 and ws.sent[-1]["action"] == "Stop"
    assert all(item["action"] != "Test all" for item in ws.sent)


@pytest.mark.parametrize("failure, message", [("freeze_pwm", "changing PWM"),
                                                ("freeze_stamp", "timestamps"),
                                                ("lose_control", "control lost")])
def test_dynamic_fails_closed_and_stops(monkeypatch, failure, message):
    ws, args, report, clock = run_station(monkeypatch, **{failure: True})
    with pytest.raises(RuntimeError, match=message):
        check_station.test(ws, args, report, clock)
    assert ws.sent[-1]["action"] == "Stop"
    assert ws.sent[-2]["axes"] == [0.] * 4
    assert ws.mode == "Ready"
