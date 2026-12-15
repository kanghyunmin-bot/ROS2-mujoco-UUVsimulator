"""Check marker alignment, observation masks and paired trajectory metrics."""
import numpy as np
import pytest

from tools.blue_motion_audit import (
    compare_states, dropped_intervals, marker_axes, metrics, svg_path, write_trajectory_plot,
)


def test_marker_axes_flu_and_degenerate():
    # forward is +X, right is -Y and up is +Z
    p = np.array([1., 1., 0., 1., -1., 0., -1., -1., 0.])
    np.testing.assert_allclose(marker_axes(p), np.eye(3))
    assert marker_axes(np.zeros(9)) is None
    assert marker_axes(np.full(9, np.nan)) is None


def test_fixed_release_alignment_masks_and_common_reference():
    t = np.arange(4) * .01
    # Sim world is rotated 90 degrees about Z relative to mocap.
    q = np.array([2**-.5, 0, 0, 2**-.5])
    ref_pos = np.array([[0., 0., 0.], [1., 0., 0.], [2., 0., 0.], [3., 0., 0.]])
    ref_vel = np.tile([1., 0., 0.], (4, 1))
    state = np.column_stack((t, np.column_stack((np.zeros(4), np.arange(4), np.zeros(4))),
                             np.tile(q, (4, 1)), np.tile([0., 1., 0.], (4, 1))))
    candidate = state.copy()
    candidate[1:, 1] += 1.
    pmask = np.array([True, True, False, True])
    vmask = np.array([True, False, True, True])
    result, residuals = compare_states((state, candidate),
        (ref_pos, ref_vel, [np.eye(3)] * 4, pmask, vmask, np.ones(4, dtype=bool)))
    assert result['position']['baseline']['n'] == result['position']['candidate']['n'] == 3
    np.testing.assert_allclose(result['position']['baseline']['rmse'], 0., atol=1e-14)
    np.testing.assert_allclose(result['position']['candidate']['bias'], [2/3, 0., 0.], atol=1e-14)
    np.testing.assert_allclose(result['velocity']['baseline']['rmse'], 0., atol=1e-14)
    assert np.isnan(residuals[2, 0]) and np.isnan(residuals[1, 6])


def test_missing_initial_marker_never_backfills_alignment():
    state = np.column_stack((np.arange(3) * .01, np.zeros((3, 3)), np.tile([1., 0, 0, 0], (3, 1)), np.zeros((3, 3))))
    ok = np.ones(3, dtype=bool)
    marker = np.array([False, True, True])
    result, residual = compare_states((state, state),
        (np.zeros((3, 3)), np.zeros((3, 3)), [None, np.eye(3), np.eye(3)], ok, ok, marker))
    assert not result['initial_alignment_available'] and result['position'] is None
    assert np.isnan(residual[:, :12]).all()
    assert result['body_velocity']['baseline']['n'] == 2
    assert np.isnan(residual[0, 12:]).all()
    np.testing.assert_array_equal(residual[1:, 12:], 0.)


def test_rejects_unpaired_states():
    state = np.column_stack((np.arange(3) * .01, np.zeros((3, 3)), np.tile([1., 0, 0, 0], (3, 1)), np.zeros((3, 3))))
    candidate = state.copy()
    candidate[0, 1] = 1.
    ok = np.ones(3, dtype=bool)
    with pytest.raises(ValueError, match='Different initial'):
        compare_states((state, candidate), (np.zeros((3, 3)), np.zeros((3, 3)), [np.eye(3)] * 3, ok, ok, ok))
    with pytest.raises(ValueError):
        metrics(np.full((1, 3), np.nan))


def test_dropped_intervals_keep_both_boundaries():
    t = np.arange(5)*.01
    assert dropped_intervals(t, [False, False, True, False, True]) == [[0., .01], [.03, .03]]


def test_body_velocity_uses_each_instantaneous_orientation_and_common_mask():
    t = np.arange(4) * .01
    q90 = [2**-.5, 0., 0., 2**-.5]
    state = np.column_stack((t, np.zeros((4, 3)),
                             np.array([[1., 0., 0., 0.], q90, q90, q90]),
                             np.tile([1., 0., 0.], (4, 1))))
    candidate = state.copy()
    candidate[1, 4:8] = [1., 0., 0., 0.]
    candidate[3, 4:8] = 0.  # exclude invalid simulation orientation from both
    r90 = np.array([[0., -1., 0.], [1., 0., 0.], [0., 0., 1.]])
    marker = np.array([True, True, False, True])
    reference = (np.zeros((4, 3)), np.tile([1., 0., 0.], (4, 1)),
                 [np.eye(3), r90, None, r90], np.ones(4, dtype=bool),
                 np.ones(4, dtype=bool), marker)
    result, residuals = compare_states((state, candidate), reference)
    assert result['body_velocity_valid'] == 2
    assert result['body_velocity']['baseline']['n'] == result['body_velocity']['candidate']['n'] == 2
    np.testing.assert_allclose(result['body_velocity']['baseline']['rmse'], [0., 0., 0.], atol=1e-14)
    np.testing.assert_allclose(result['body_velocity']['candidate']['rmse'], [2**-.5, 2**-.5, 0.], atol=1e-14)
    assert np.isnan(residuals[2:, 12:]).all()


def test_decimated_svg_segments_preserve_unsampled_gap():
    x = np.arange(8, dtype=float)
    y = x.copy()
    y[2] = np.nan  # not selected by stride=4
    path = svg_path(x, y, stride=4)
    assert path == 'M0.0,0.0 L1.0,1.0 M3.0,3.0 L7.0,7.0'


def test_trajectory_overlay_preserves_reference_gap(tmp_path):
    import xml.etree.ElementTree as ET

    t = np.arange(8) * .01
    state = np.column_stack((t, np.tile(np.arange(8)[:, None], (1, 3)),
                             np.tile([1., 0., 0., 0.], (8, 1)), np.zeros((8, 3))))
    residual = np.zeros((8, 18))
    residual[2, :6] = np.nan
    out = tmp_path / 'trajectory.svg'
    write_trajectory_plot(out, 'test', (state, state), residual)
    root = ET.parse(out).getroot()
    paths = root.findall('{http://www.w3.org/2000/svg}path')
    assert len(paths) == 9
    assert all(paths[i].attrib['d'].count('M') == 2 for i in (0, 3, 6))
    assert all(paths[i].attrib['d'].count('M') == 1 for i in (1, 2, 4, 5, 7, 8))
