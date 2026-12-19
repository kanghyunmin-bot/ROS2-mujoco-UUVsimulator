"""End-to-end DFKI field preservation and native launch contract."""
import argparse
from types import SimpleNamespace

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

import prepare_dfki_bluerov2 as prepare
import replay_bluerov2_dfki as replay
from sim.runtime.cli_initial_state import add_initial_state_args


@pytest.fixture
def tracks(tmp_path):
    def samples(name, fields, row):
        times = np.arange(31) / 100
        values = np.tile(row, (len(times), 1)).astype(float)
        if name == "pose":
            values += times[:, None] * [.11, -.08, .03]
        prepare.save(tmp_path / f"{name}.csv", np.c_[times, values], ["time", *fields])

    samples("pose", ["pos_x", "pos_y", "pos_z"], [2.125, -3.5, 1.5])
    samples("velocity", ["linear_x", "linear_y", "linear_z"], [.11, -.08, .03])
    samples("attitude", ["roll", "pitch", "yaw", "roll_speed", "pitch_speed", "yaw_speed"],
            [.1, -.22, .4, -1e-8, .21, .32])
    # Deliberately disagree with onboard yaw. Tracking velocity must stay in the world frame.
    fields = [f"rov_{n}_{ax}" for n in ("front_left", "front_right", "back_right") for ax in "xyz"]
    samples("qtm_rov", fields, [.1, .1, 0., .1, -.1, 0., -.1, -.1, 0.])
    samples("pressure2", ["press_abs"], [144000.])
    samples("rc-out", [f"channel{i}" for i in range(1, 7)], [1500] * 6)
    samples("battery", ["voltages_01"], [15.1])
    for tag, enabled in (("legacy", False), ("tracking", True)):
        prepare.prepare(tmp_path, tmp_path / tag, "random", tracking_start=enabled)
    return tuple(replay.read_rows(tmp_path / tag / "real.csv") for tag in ("legacy", "tracking"))


def launch(real, enabled=True):
    seed = replay.initial_state(real)
    argv, release = replay.release_arguments(real, seed, tracking_start=enabled)
    parser = argparse.ArgumentParser()
    add_initial_state_args(parser)
    return parser.parse_args(argv), release


def test_tracking_round_trip_and_unchanged_defaults(tracks):
    legacy, aligned = tracks
    assert set(aligned.dtype.names) - set(legacy.dtype.names) == set(prepare.TRACKING_COLUMNS)
    for col in legacy.dtype.names:
        np.testing.assert_array_equal(aligned[col], legacy[col])
    old, release = launch(legacy, False)
    assert release is None and old.initial_position_xy is None
    assert vars(old) == vars(launch(aligned, False)[0])
    assert old.release_angular_velocity_body[0] == -1e-8
    new, state = launch(aligned)
    assert new.initial_position_xy == [2.125, -3.5]
    assert new.release_angular_velocity_body == [-1e-8, -.21, -.32]
    np.testing.assert_allclose(new.initial_rpy_rad, [.1, .22, np.pi / 2 - .4], atol=1e-10)
    r = Rotation.from_euler("xyz", new.initial_rpy_rad)
    np.testing.assert_allclose(r.apply(new.release_linear_velocity_body), [.11, -.08, .03], atol=1e-12)
    assert not np.allclose(new.release_linear_velocity_body, old.release_linear_velocity_body)
    assert state.xy == tuple(new.initial_position_xy)


def test_missing_tracking_or_changed_start_is_rejected(tracks):
    old, real = tracks
    with pytest.raises(ValueError, match="--tracking-start"):
        launch(old)
    for key in prepare.TRACKING_COLUMNS:
        damaged = real.copy()
        damaged[key][0] = np.nan
        with pytest.raises(ValueError, match="Missing tracking"):
            launch(damaged)
    real["pitch_deg"][0] = np.nan
    with pytest.raises(ValueError, match="cannot skip"):
        launch(real)


@pytest.mark.parametrize("field,value", [
    ("roll_rate_radps", -8.6057494e-5), ("tracking_y_m", -1e-10),
    ("tracking_x_m", -1e-13), ("yaw_rate_radps", 1e-12),
])
def test_scientific_notation_through_runner_parser(tracks, field, value):
    _, real = tracks
    real[field][0] = value
    options, _ = launch(real)
    got = {"roll_rate_radps": options.release_angular_velocity_body[0],
           "yaw_rate_radps": -options.release_angular_velocity_body[2],
           "tracking_x_m": options.initial_position_xy[0], "tracking_y_m": options.initial_position_xy[1]}
    assert value.hex() == got[field].hex()


def test_check_released_joint_before_first_step(tracks):
    _, real = tracks
    _, release = launch(real)
    r = Rotation.from_euler("xyz", release.rpy)
    q = np.r_[41., release.xy, -3., r.as_quat()[[3, 0, 1, 2]]]
    v = np.r_[42., 43., .11, -.08, .03, release.omega_body]
    initial = SimpleNamespace(world_qpos_adr=1, world_qvel_adr=2, water_surface_z=0.,
                              data=SimpleNamespace(qpos=q, qvel=v), bar30_depth_now_m=lambda: 3.07,
                              base_state=SimpleNamespace(bar30_site_id=0))
    for reference, target in (("pressure", 3.07), ("base_link", 3.)):
        result = replay.verify_tracking_start(initial, release, reference, target)
        assert max(result["absolute_error"].values()) < 1e-10
        assert result["position_world_m"] == [2.125, -3.5, -3.]
        with pytest.raises(ValueError, match="Release mismatch"):
            replay.verify_tracking_start(initial, release, reference, target + .001)
    for arr, i in ((q, 1), (q, 4), (v, 2), (v, 7)):
        before = arr[i]
        arr[i] += .01
        with pytest.raises(ValueError, match="Release mismatch"):
            replay.verify_tracking_start(initial, release, "pressure", 3.07)
        arr[i] = before
    initial.base_state.bar30_site_id = -1
    with pytest.raises(ValueError, match="Bar30"):
        replay.verify_tracking_start(initial, release, "pressure", 3.07)
