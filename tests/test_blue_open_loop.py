"""Adverse cases for the Standard-six open-loop archive reader."""
import hashlib

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from tools import blue_open_loop as blue


def test_fit_is_bounded_and_export_is_explicit():
    u = np.zeros(11)
    np.testing.assert_allclose(blue.parameters(u), [1., 0., 0., 0., 0., 0., 0., 1., 0., 0., .02])
    stock = blue.cad_profile(u)["transfer"]
    assert stock["displacement_source"] == "bluerov2_cad"
    u[0], u[1], u[10] = 1., .5, -1.
    changed = blue.cad_profile(u)["transfer"]
    np.testing.assert_allclose(changed["linear_damping_linear"],
                               np.array(stock["linear_damping_linear"])*2 + [20., 0., 0.])
    assert changed["cob_z_offset"] == pytest.approx(.005)
    assert blue.cad_profile(np.zeros(11))["transfer"] == stock
    for bad in (np.full(11, np.nan), np.zeros(12), -np.ones(11), [2.]+[0.]*10):
        with pytest.raises(ValueError):
            blue.cad_profile(bad)


def test_independent_starts_require_a_separate_recording():
    train = {k: dict(n=30, trial=t, bag=t) for k, t in blue.TRAIN.items()}
    case = {"r0": dict(offset=0, n=300, trial="serpentine", bag="different")}
    excluded = blue.STARTS - set(case)
    blue.validate_split(train, case, excluded)
    with pytest.raises(ValueError):
        blue.validate_split(train, case, blue.STARTS)
    case["r0"]["bag"] = "random"
    with pytest.raises(ValueError):
        blue.validate_split(train, case, excluded)


def test_early_termination_never_scores_a_complete_start():
    blue.check_event("contact", 400, 1, 3)
    blue.check_event("bounds", 401, 2, 3)
    blue.check_event("complete", 600, 3, 3)
    for event, ticks, n in (("complete", 400, 2), ("contact", 600, 3), ("bounds", 401, 1),
                            ("unknown", 600, 2), ("complete", 600.1, 3)):
        with pytest.raises(ValueError):
            blue.check_event(event, ticks, n, 3)


def test_paired_errors_share_masks_and_weight_starts_equally():
    a = np.array([[1.], [1.]])
    b = np.array([[2.], [2.]])
    c = np.array([[3.], [np.nan]])
    data = dict(i=dict(x=a, y=b), j=dict(x=c, y=2*c), k=dict(x=a[:1], y=b))
    score = blue.paired(data, "x", "y", 2, 0)
    assert score["starts"] == ["i", "j"] and score["left_wins"] == 2
    np.testing.assert_allclose(score["rmse"], np.sqrt([5., 20.]))
    assert "rmse" not in blue.paired(data, "x", "y", 3, 0)
    data["j"]["y"] = b
    with pytest.raises(ValueError):
        blue.paired(data, "x", "y", 2, 0)


def test_zero_time_is_checked_and_intermediate_probe_does_not_count():
    obs = np.zeros((301, 7))
    obs[1, 5] = np.radians(179.)
    states = np.zeros((3, 13))
    states[:, 3:7] = Rotation.from_euler("z", [0, 90, -179], degrees=True).as_quat()
    states[2, :3] = [3., 4., -.2]
    np.testing.assert_allclose(blue.errors(obs, states), [[2., 2., 5., .2]], atol=1.e-10)
    states[0, 1] = .01
    with pytest.raises(ValueError):
        blue.errors(obs, states)


def test_manifest_requires_the_saved_digest_and_rejects_corruption(tmp_path):
    root = tmp_path / "results.sha256"
    root.write_text("unrecognized catalog")
    trusted = hashlib.sha256(root.read_bytes()).hexdigest()
    root.write_text("changed")
    with pytest.raises(ValueError, match="changed evidence"):
        blue.Archive(tmp_path, trusted)


def test_duplicate_json_keys_and_nonfinite_values_are_rejected(tmp_path):
    archive = object.__new__(blue.Archive)
    archive.root = tmp_path
    path = tmp_path / "cases.json"
    for raw in ('{"r0": {}, "r0": {}}', '{"r0": {"n": NaN}}'):
        path.write_text(raw)
        archive.hashes = {path.name: hashlib.sha256(path.read_bytes()).hexdigest()}
        with pytest.raises(ValueError):
            archive.read(path.name)


def test_manifest_cannot_redirect_to_a_different_file(tmp_path):
    archive = object.__new__(blue.Archive)
    archive.root = tmp_path
    path = tmp_path / "source"
    path.write_text("untouched")
    alias = tmp_path / "alias"
    alias.symlink_to(path)
    archive.hashes = {alias.name: hashlib.sha256(path.read_bytes()).hexdigest()}
    with pytest.raises(ValueError):
        archive.checked(alias.name)


def test_fit_selection_requires_a_complete_history():
    u = [0.] * 11
    history = [dict(id=i, u=u, loss=1. + i, complete=[True]*6) for i in range(27)]
    fit = dict(arm="cad", group="both", keys=list(blue.TRAIN), best=0, u=u, score=1.,
               a=blue.parameters(u).tolist(), history=history)
    blue.validate_fit(fit, "cad", u)
    for changes in (dict(best=-1), dict(best=True), dict(score=2.), dict(group="circle"),
                    dict(keys=list(blue.TRAIN)[1:]), dict(history=history[:-1])):
        with pytest.raises(ValueError):
            blue.validate_fit({**fit, **changes}, "cad", u)
    for invalid in (dict(id=1), dict(complete=[False]*6), dict(loss=-1.0),
                    dict(u=[1.1]*11), dict(loss=float("nan"))):
        with pytest.raises(ValueError):
            blue.validate_fit({**fit, "history": [{**history[0], **invalid}, *history[1:]]}, "cad", u)


def test_strict_sample_count_and_bounds():
    for n in (True, 1., -1):
        with pytest.raises(ValueError):
            blue.check_event("complete", 200, n, 1)
    for invalid in ([True] + [0.] * 10, ["0"] * 11):
        with pytest.raises(ValueError):
            blue.parameters(invalid)


def test_cad_timeline_and_stop_proof(tmp_path):
    name = 'cad.npz'
    archive = object.__new__(blue.Archive)
    archive.root = tmp_path
    path = tmp_path/name
    z = np.zeros((3, 13))
    z[:, 6] = 1.
    z[:, 2] = -2.
    controls = np.zeros((8, 6))
    loads = np.zeros((2, 11))
    loads[:, 0] = [.0005, .1]
    data = dict(z=z, ticks=200, event="complete", controls=controls, cost=np.ones(200),
                ncon=0, stop=np.empty(0), loads=loads)
    note = dict(event="complete", ticks=200, n=1)

    def read(**changes):
        np.savez(path, **{**data, **changes})
        archive.hashes = {name: hashlib.sha256(path.read_bytes()).hexdigest()}
        return blue.cad_states(archive.checked(name), note, controls)

    np.testing.assert_array_equal(read(), z)
    for invalid in (dict(loads=loads[::-1]), dict(stop=z[0]), dict(ticks=200.1),
                    dict(controls=controls[:-1]), dict(ncon=-1), dict(cost=np.zeros(200))):
        with pytest.raises(ValueError):
            read(**invalid)
    note.update(ticks=199, n=0, event="bounds")
    partial = dict(ticks=199, event="bounds", cost=np.ones(199), z=z[:2], loads=loads[:1])
    with pytest.raises(ValueError):
        read(**partial, stop=z[0])
    stop = z[0].copy()
    stop[2] = -.5
    np.testing.assert_array_equal(read(**partial, stop=stop), z[:2])


def test_frozen_regression_allocation_is_one_to_one():
    frozen = {e: {"both": [0.5] * 11} for e in blue.MODELS}
    jobs = []
    for e in blue.MODELS:
        for mode in ("stock", "both"):
            u = [0.] * 11 if mode == "stock" else frozen[e]["both"]
            jobs.append(dict(engine=e, key="r0", condition=mode, source="regression",
                             u=u, trace=blue.trace_name(e, "r0", u)))
    blue.validate_allocation(jobs, {"r0"}, frozen)
    for bad in (jobs[:-1], jobs + jobs[:1], [dict(jobs[0], trace="different"), *jobs[1:]],
                [dict(jobs[0], source="inputs"), *jobs[1:]]):
        with pytest.raises(ValueError):
            blue.validate_allocation(bad, {"r0"}, frozen)


def test_native_clock_and_boundary_state(tmp_path):
    path = tmp_path / "trace"
    rows = np.zeros((3, 32))
    rows[:, 0] = [0., .0005, .1]
    note = dict(event="bounds", ticks=210, n=1, engine="sf0", a=blue.parameters([0.]*11))
    physical = "10.012 10.012 .009938640726235754 0 0 .02 .099 .178 .269"
    audit = "210 2 1e-10 -5 0 0 .1 0 0 0"

    def read(stop_tick=210, stop_z=-.5, header=physical, footer=audit):
        stop = [stop_tick, 0., 0., stop_z] + [0.] * 10
        np.savetxt(path, rows, header="physical " + header,
                   footer="stop " + " ".join(map(str, stop)) + "\naudit " + footer)
        return blue.stonefish_states(path, note)

    assert read().shape == (3, 13)
    for bad in ("10.012 49.1", physical.replace(".099", "nan"),
                physical.replace(".02 ", "-.02 "), physical.replace("10.012 .009", "49.1 .009")):
        with pytest.raises(ValueError):
            read(header=bad)
    for bad in ("210", audit.replace("1e-10", "inf"), audit.replace(" .1 ", " 0 ")):
        with pytest.raises(ValueError):
            read(footer=bad)
    note["engine"] = "sf"
    with pytest.raises(ValueError):
        read()
    registered = physical.replace("10.012 .009", "49.10476562744548 .009")
    assert read(header=registered).shape == (3, 13)
    with pytest.raises(ValueError, match="mass"):
        read(header=physical.replace("10.012 .009", "10.5 .009"))
    note["engine"] = "sf0"
    with pytest.raises(ValueError):
        read(stop_tick=209)
    with pytest.raises(ValueError):
        read(stop_z=-1.)
    rows[-1, 0] = .2
    with pytest.raises(ValueError):
        read()


def test_native_packet_preserves_all_commands_and_initial_twist(tmp_path):
    path = tmp_path / "r0.packet"
    launch = np.array([0., 0., -2., .1, .2, 0., 0., 0., 0., 0., .4, .5])
    commands = np.zeros((2400, 6))
    dt = np.full(2480, .0125)
    dt[80] = .0005
    drive = dict(s=launch, rotor=commands, F=commands, dt=dt)
    header = "2400 0\n0 0 -2 0 0 0 1 .1 .2 0 0 .4 .5\n"
    line = "0 0 0 0 0 0\n"
    path.write_text(header + line * 2400)
    rotor, initial = blue.check_drive(path, drive)
    np.testing.assert_array_equal(rotor, commands)
    np.testing.assert_array_equal(initial[7:], [.1, .2, 0., 0., .4, .5])
    for change in (dict(s=-launch), dict(rotor=commands[:-1]), dict(rotor=commands+1), dict(F=commands+1),
                   dict(dt=np.full(2480, .0125))):
        with pytest.raises(ValueError):
            blue.check_drive(path, {**drive, **change})
    for change in (header + line * 2399, header.replace("2400", "2399") + line * 2400):
        path.write_text(change)
        with pytest.raises(ValueError):
            blue.check_drive(path, drive)


def test_partial_xy_is_not_a_valid_optical_sample():
    obs = np.zeros((301, 7))
    obs[1, 0] = np.nan
    states = np.zeros((3, 13))
    states[:, 6] = 1.
    with pytest.raises(ValueError):
        blue.errors(obs, states)
