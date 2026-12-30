"""Checks specific to the reduced solver and active-set allocator."""

import numpy as np
import pytest
from iarc_flight.trajectories import min_snap as snap
from iarc_flight.trajectories import min_snap_time as timing
from numpy.testing import assert_allclose


def test_different_routes_and_sizes_reuse_only_constants():
    rng = np.random.default_rng(17)
    for n in (4, 4, 24, 2, 1, 12):
        w = rng.normal(size=(n + 1, 3))
        T = rng.uniform(0.5, 2, n)
        c = snap.solve_min_derivative(w, T, 4)
        assert_allclose(c[:, 0], w[:-1])
        assert_allclose(c.sum(axis=1), w[1:], atol=1e-10)
        # A uniform time change preserves the normalized solution.
        assert_allclose(snap.solve_min_derivative(w, 3 * T, 4), c, atol=1e-9)
        peaks = timing.segment_peaks(w, T)
        p = snap.PiecewisePolynomial(c, T)
        for m in (1, 2):
            assert_allclose(peaks[m - 1].max(), p.peak(m, 400), atol=1e-9)


def test_yaw_only_and_repeated_waypoints():
    points = np.zeros((4, 4))
    points[:, 3] = [3.0, -3.0, -3.0, -1.0]
    r = timing.optimize_times(points, 2.0, 3.0, 1.0)
    assert r.success
    assert_allclose(r.durations, [2 * np.pi - 6, 0.1, 2.0])
    assert_allclose(r.peak_speed, 0.0)
    assert_allclose(r.peak_accel, 0.0)


def test_single_leg_and_clamped_samples():
    config = snap.MinSnapConfig(
        time_optimal=True,
        v_max={"go": 1.0},
        a_max={"go": 2.0},
        keyframes=[snap.Keyframe(x=2.0, y=-1.0, z=3.0, yaw=-3.0, mode="go")],
    )
    plan = config.build(np.zeros(3), 3.0)
    assert plan.time_allocation.success
    assert_allclose(max(plan.max_speed, plan.max_accel / 2), 1.0)
    for t in (-1.0, 0.0, 0.3 * plan.total_time, plan.total_time, plan.total_time + 1):
        sample = plan.sample(t)
        assert_allclose(sample.position, plan.position(t), atol=1e-10)
        assert_allclose(sample.velocity, plan.position(t, 1), atol=1e-10)
        assert_allclose(sample.acceleration, plan.position(t, 2), atol=1e-10)
        assert_allclose(sample.yaw, plan.yaw(t)[0], atol=1e-10)


def test_qp_failure_retries_slsqp(monkeypatch):
    class FailedQP:
        @staticmethod
        def solve(*args, **kwargs):
            return None, None, -1, {}

    points = np.array([[0.0, 0.0, 0.0, 0.0], [1.0, 2.0, 3.0, 0.0], [3.0, 0.0, 1.0, 0.0]])
    active = timing.optimize_times(points, 2.0, 3.0)
    if timing.daqp is not None:
        assert active.status.startswith("Active-set")
    monkeypatch.setattr(timing, "daqp", FailedQP)
    fallback = timing.optimize_times(points, 2.0, 3.0)
    assert fallback.success and fallback.status.startswith("SLSQP")
    assert_allclose(active.total_time, fallback.total_time, rtol=1e-5)


@pytest.mark.skipif(snap._native is None, reason="optional C++ kernel not built")
def test_native_matches_lapack(monkeypatch):
    rng = np.random.default_rng(35)
    w = rng.normal(size=(17, 3))
    T = rng.uniform(0.3, 2.5, 16)
    limits = (np.full(16, 3.0), np.full(16, 4.0))

    def evaluate():
        return (
            snap.solve_min_derivative(w, T, 4),
            snap.solve_min_derivative(w[:, :1], T, 2),
            timing.segment_peaks(w, T),
            *timing._limit_ratios(w, T, *limits),
        )

    native = evaluate()
    monkeypatch.setattr(snap, "_native", None)
    monkeypatch.setattr(timing, "_native", None)
    for actual, expected in zip(native, evaluate()):
        assert_allclose(actual, expected, rtol=1e-6, atol=1e-8)
