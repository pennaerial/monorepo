"""Time allocation for min snap.

Solves the shortest leg times T for the min-snap path through given points such that each
leg i stays under its v_max[i] and a_max[i]

SLSQP (scipy) over T with limits.
The banded polynomial solve supplies exact coefficient derivatives with respect to T.
If SLSQP fails, the initial guess is used.

This problem has
 - few variables
 - many (mostly inactive) ineq constraints, a dense Jacobian
 - exact gradients
 - a good initial guess
SLSQP's dense QP subproblem handles that well. SNOPT via Drake gave the same T but was slow
"""

from __future__ import annotations

import math
import time
from dataclasses import dataclass
from functools import lru_cache

import numpy as np
from scipy.optimize import minimize

from iarc_flight.trajectories.min_snap import (
    _solve_min_derivative,
    solve_min_derivative,
    unwrap_yaws,
)

R, N = 4, 8  # snap derivative order, coefficients per polynomial
SAMPLES = 12  # limit checks per leg (24 is ~2x slower for a ~0.5% shorter path)
T_MIN = 0.1  # s


def _basis(s: np.ndarray, m: int) -> np.ndarray:
    """(len(s), N): basis @ coeffs is the m-th s-derivative at s."""
    powers = np.arange(N - m)
    basis = np.zeros((len(s), N))
    basis[:, m:] = s[:, None] ** powers * [math.perm(i, m) for i in range(m, N)]
    return basis


@lru_cache(maxsize=8)
def _sample_bases(count: int) -> tuple[np.ndarray, np.ndarray]:
    """Velocity and acceleration bases depend only on the normalized grid."""
    s = np.linspace(0.0, 1.0, count)
    return _basis(s, 1), _basis(s, 2)


def _limit_ratios(w, T, v_max, a_max, s=None):
    """Limit ratios at samples s of every leg, and their gradients with respect to T.

    g (2, M, S): g[0] = |v|^2 / v_max^2, g[1] = |a|^2 / a_max^2; the limits hold where g <= 1.
    dg (2, M, S, M): dg[..., j] = dg / dT_j.
    """
    M = len(T)
    c, dc = _solve_min_derivative(w, T, R, gradient=True)
    assert dc is not None

    bases = _sample_bases(SAMPLES) if s is None else (_basis(s, 1), _basis(s, 2))
    flat_dc = dc.reshape(M, N, -1)
    g, dg = [], []
    for m, lim in ((1, v_max), (2, a_max)):  # m = 1: velocity, m = 2: acceleration
        basis = bases[m - 1]
        scale = T**m
        X = (basis @ c) / scale[:, None, None]  # (M, S, D)
        # X_k = B c_k / T_k^m: the coefficients move with every T_j, and T_k^-m adds
        # -m X_k / T_k when j == k
        dX = (basis @ flat_dc).reshape(M, len(basis), -1, M) / scale[:, None, None, None]
        dX[np.arange(M), :, :, np.arange(M)] -= m * X / T[:, None, None]
        g.append((X**2).sum(axis=2) / lim[:, None] ** 2)
        dg.append(2 * (X[:, :, None, :] @ dX)[:, :, 0, :] / lim[:, None, None] ** 2)
    return np.stack(g), np.stack(dg)


def segment_peaks(w: np.ndarray, T: np.ndarray, per_segment: int = 400) -> np.ndarray:
    """Peak |v| and |a| per leg on a dense grid, (2, M)."""
    c = solve_min_derivative(w, T, R)
    return np.array(
        [
            np.linalg.norm(basis @ c, axis=2).max(1) / T**m
            for m, basis in enumerate(_sample_bases(per_segment), 1)
        ]
    )


def _stretch(v, a, v_max, a_max) -> float:
    """Uniform factor on T that puts the worst leg exactly on its limit."""
    return float(max(np.max(v / v_max), np.sqrt(np.max(a / a_max))))


@dataclass
class TimeAllocation:
    durations: np.ndarray  # (M,) s
    success: bool  # SLSQP converged
    status: str
    stretch: float  # factor applied after SLSQP (1 = already within limits)
    peak_speed: np.ndarray  # (M,) per leg, dense grid
    peak_accel: np.ndarray
    solve_time: float  # s

    @property
    def total_time(self) -> float:
        return float(self.durations.sum())


def optimize_times(points, v_max, a_max, yaw_rate_max: float | None = None) -> TimeAllocation:
    """points (M+1, 4) of x, y, z, yaw; v_max, a_max scalars or (M,), leg i is points[i] -> [i+1]."""
    t0 = time.perf_counter()
    points = np.asarray(points, float)
    w, M = points[:, :3], len(points) - 1
    v_max, a_max = (np.broadcast_to(np.asarray(x, float), (M,)) for x in (v_max, a_max))
    lo = np.full(M, T_MIN)
    if yaw_rate_max:
        lo = np.maximum(lo, np.abs(np.diff(unwrap_yaws(list(points[:, 3])))) / yaw_rate_max)

    # T_0 is safe initial guess off of distance
    dist = np.linalg.norm(np.diff(w, axis=0), axis=1)
    T0 = np.maximum(lo, np.maximum(1.5 * dist / v_max, np.sqrt(6.0 * dist / a_max)))
    T0 = np.maximum(lo, T0 * _stretch(*segment_peaks(w, T0), v_max, a_max))

    # SLSQP asks for the constraint and its Jacobian separately at the same T, so cache the
    # last evaluation (one banded factorization gives both)
    last: dict = {}

    def ratios(T: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        if last.get("T") is None or not np.array_equal(last["T"], T):
            g, dg = _limit_ratios(w, T, v_max, a_max)
            last.update(T=T.copy(), g=g.ravel(), dg=dg.reshape(-1, M))
        return last["g"], last["dg"]

    res = minimize(
        lambda T: T.sum(),  # same minimizer as the total time squared, better scaled
        T0,
        jac=lambda T: np.ones(M),
        method="SLSQP",
        bounds=[(lb, None) for lb in lo],
        constraints=[  # SLSQP wants fun >= 0: 1 - g >= 0 where the limits hold
            {
                "type": "ineq",
                "fun": lambda T: 1.0 - ratios(T)[0],
                "jac": lambda T: -ratios(T)[1],
            }
        ],
        options={"ftol": 1e-6, "maxiter": 200},
    )

    ok, status = bool(res.success), str(res.message)
    Tf = np.maximum(lo, res.x) if ok else T0
    # Uniform stretching leaves the normalized polynomials unchanged.
    v, a = segment_peaks(w, Tf)
    k = max(1.0, _stretch(v, a, v_max, a_max))
    Tf *= k
    v /= k
    a /= k**2
    return TimeAllocation(Tf, ok, status, k, v, a, time.perf_counter() - t0)
