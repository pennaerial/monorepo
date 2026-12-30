"""Regression checks for the fixed-time solve and the time allocator."""

import numpy as np
import pytest
from iarc_flight.trajectories.min_snap import solve_min_derivative
from iarc_flight.trajectories.min_snap_time import _limit_ratios, optimize_times, segment_peaks
from numpy.polynomial import polynomial as P
from numpy.testing import assert_allclose

W = np.array([[0.0, 1.0, 0.0], [1.0, 2.0, -1.0], [3.0, 0.0, 1.0], [2.0, 1.0, 2.0]])
T = np.array([1.2, 0.8, 1.7])
V = np.array([2.0, 3.0, 2.5])
A = np.array([3.0, 2.0, 4.0])


@pytest.mark.parametrize("r, w", [(4, W), (2, W[:, :1])])
def test_waypoints_rest_and_continuity(r, w):
    c = solve_min_derivative(w, T, r)
    # Evaluate both sides directly. Sampling at a knot would only check the right leg.
    assert_allclose(c[:, 0], w[:-1], atol=1e-10)
    assert_allclose(c.sum(axis=1), w[1:], atol=1e-10)
    for m in range(1, 2 * r - 1):
        d = P.polyder(c, m, axis=1) / T[:, None, None] ** m
        left, right = d[:, 0], d.sum(axis=1)
        assert_allclose(right[:-1], left[1:], atol=1e-8)
        if m < r:
            assert_allclose([left[0], right[-1]], 0, atol=1e-9)


def test_limit_jacobian():
    _, jac = _limit_ratios(W, T, V, A)
    h = 1e-5
    for j, step in enumerate(h * np.eye(len(T))):
        plus, _ = _limit_ratios(W, T + step, V, A)
        minus, _ = _limit_ratios(W, T - step, V, A)
        assert_allclose(jac[..., j], (plus - minus) / (2 * h), rtol=2e-5, atol=2e-7)


def test_stretched_peaks():
    result = optimize_times(np.column_stack((W, np.zeros(len(W)))), V, A)
    assert result.success
    peaks = segment_peaks(W, result.durations)
    assert_allclose([result.peak_speed, result.peak_accel], peaks, atol=1e-9)
    assert np.all(peaks <= np.array([V, A]) + 1e-9)
