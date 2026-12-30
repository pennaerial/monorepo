"""Minimum-snap time allocation with sampled speed and acceleration limits.

Use damped BFGS with active-set QP steps. If DAQP is missing or an iteration
fails, retry with SciPy SLSQP from the original guess. Both paths recheck
the result on a denser grid and uniformly stretch the durations if needed.
"""

from __future__ import annotations

import math
import time
from dataclasses import dataclass
from functools import lru_cache

import numpy as np
from scipy.optimize import minimize

from iarc_flight.trajectories.min_snap import (
    _hermite,
    _native,
    _solve_endpoints,
    unwrap_yaws,
)

try:
    import daqp
except ImportError:
    daqp = None

R, N = 4, 8  # snap derivative order, coefficients per polynomial
SAMPLES = 12  # limit checks per leg (24 is ~2x slower for a ~0.5% shorter path)
T_MIN = 0.1  # s


def _basis(s: np.ndarray, m: int) -> np.ndarray:
    """(len(s), N): basis @ coeffs is the m-th s-derivative at s."""
    powers = np.arange(N - m)
    basis = np.zeros((len(s), N))
    basis[:, m:] = s[:, None] ** powers * [math.perm(i, m) for i in range(m, N)]
    return basis


def _bases(s):
    """Map normalized endpoint data directly to both sampled derivatives."""
    return np.stack((_basis(s, 1), _basis(s, 2))) @ _hermite(R)[0]


@lru_cache(maxsize=8)
def _sample_bases(count: int):
    return _bases(np.linspace(0.0, 1.0, count))


def _limit_ratios(w, T, v_max, a_max, s=None):
    """Squared limit ratios (2,M,S) and their time Jacobian (2,M,S,M)."""
    M = len(T)
    data, dd = _solve_endpoints(w, T, R, gradient=True)
    assert dd is not None
    bases = _sample_bases(SAMPLES) if s is None else _bases(s)
    if _native is not None and w.shape[1] == 3:
        return _native.ratios(data, dd, T, bases, v_max, a_max)
    # Weight each sampled row by the inverse squared time and limit.
    scale = np.array([T * v_max, T * T * a_max]) ** -2
    X = bases[:, None] @ data
    g = np.einsum("...d,...d->...", X, X) * scale[:, :, None]
    # Differentiate squared norms before expanding over duration columns.
    weights = X[:, :, :, None, :] * bases[:, None, :, :, None]
    dg = weights.reshape(2, M, len(bases[0]), -1) @ dd.reshape(M, -1, M)
    dg *= (2 * scale)[:, :, None, None]
    k = np.arange(M)
    dg[0, k, :, k] -= (2 / T)[:, None] * g[0]
    dg[1, k, :, k] -= (4 / T)[:, None] * g[1]
    return g, dg


def segment_peaks(w: np.ndarray, T: np.ndarray, per_segment: int = 400) -> np.ndarray:
    """Peak |v| and |a| per leg on a dense grid, (2, M)."""
    data, _ = _solve_endpoints(w, T, R)
    bases = _sample_bases(per_segment)
    if _native is not None and w.shape[1] == 3:
        return _native.peaks(data, T, bases)
    X = bases[:, None] @ data
    return np.sqrt(np.einsum("...d,...d->...", X, X).max(axis=2)) / np.array([T, T * T])


def _stretch(v, a, v_max, a_max) -> float:
    """Uniform factor on T that puts the worst leg exactly on its limit."""
    return float(max(np.max(v / v_max), np.sqrt(np.max(a / a_max))))


@dataclass
class TimeAllocation:
    durations: np.ndarray  # (M,) s
    success: bool  # time optimization converged
    status: str
    stretch: float  # factor applied after time optimization (1 = already within limits)
    peak_speed: np.ndarray  # (M,) per leg, dense grid
    peak_accel: np.ndarray
    solve_time: float  # s

    @property
    def total_time(self) -> float:
        return float(self.durations.sum())


def _active_sqp(w, T, lo, v_max, a_max):
    """Damped BFGS SQP with DAQP active-set subproblems. Return None on failure."""
    if daqp is None:
        return None
    M = len(T)
    ones = np.ones(M)
    B = np.eye(M)
    g, jac = _limit_ratios(w, T, v_max, a_max)
    J = jac.reshape(-1, M)
    upper = np.full(M + g.size, np.inf)
    lower = np.full_like(upper, -np.inf)
    penalty = np.zeros(g.size)
    for _ in range(40):
        if not (np.isfinite(g).all() and np.isfinite(J).all()):
            return None
        # Minimize 1' d + d' B d / 2, subject to J d <= 1-g and T+d >= lo.
        lower[:M] = lo - T
        slack = 1 - g.ravel()
        # Start with near-active samples. Check the omitted linear inequalities
        # before accepting the QP solution, retrying with all rows if necessary.
        rows = np.flatnonzero(slack < 0.25)
        size = M + len(rows)
        upper[M:size] = slack[rows]
        d, _, flag, info = daqp.solve(B, ones, J[rows], upper[:size], lower[:size], primal_tol=1e-9)
        if flag == 1 and (np.einsum("ij,j->i", J, d) > slack + 1e-8).any():
            rows = slice(None)
            upper[M:] = slack
            d, _, flag, info = daqp.solve(B, ones, J, upper, lower, primal_tol=1e-9)
        if flag != 1 or not np.isfinite(d).all():
            return None
        if np.max(np.abs(d)) < 1e-5 and g.max() <= 1 + 1e-7:
            return T
        lam = info["lam"][M:]
        # A separate L1 penalty for each sample tracks its QP multiplier.
        # Let old weights decay gradually as the active samples move.
        penalty *= 0.5
        penalty[rows] = np.maximum(lam, penalty[rows] + 0.5 * lam)
        violation = penalty @ np.maximum(-slack, 0)
        delta = d.sum()
        predicted = delta - violation
        if predicted >= 0:
            return None
        alpha = 1.0
        for _ in range(10):
            trial = np.maximum(T + alpha * d, lo)
            new_g, new_jac = _limit_ratios(w, trial, v_max, a_max)
            change = alpha * delta + penalty @ np.maximum(new_g.ravel() - 1, 0) - violation
            if change <= 0.1 * alpha * predicted:
                break
            # Quadratic interpolation with a lower bound on the step fraction.
            slope = alpha * predicted
            alpha *= max(0.1, 0.5 * slope / (slope - change))
        else:
            return None

        # Difference of Lagrangian gradients at fixed multipliers. The objective
        # and lower bounds are linear, so only the sampled constraints contribute.
        new_J = new_jac.reshape(-1, M)
        step = trial - T
        y = np.einsum("i,ij->j", lam, new_J[rows] - J[rows])
        Bs = B @ step
        curvature = step @ Bs
        if curvature <= 0:
            return None
        sy = step @ y
        if sy < 0.2 * curvature:
            # Powell damping keeps B positive definite, even on nonconvex paths.
            y = Bs + (0.8 * curvature / (curvature - sy)) * (y - Bs)
        denom = step @ y
        if not (denom > 0 and np.isfinite(denom)):
            return None
        B += np.outer(y, y) / denom - np.outer(Bs, Bs) / curvature
        T, g, J = trial, new_g, new_J
    return None


def optimize_times(points, v_max, a_max, yaw_rate_max: float | None = None) -> TimeAllocation:
    """points (M+1, 4) of x, y, z, yaw; v_max, a_max scalars or (M,), leg i is points[i] -> [i+1]."""
    t0 = time.perf_counter()
    points = np.asarray(points, float)
    w, M = np.ascontiguousarray(points[:, :3]), len(points) - 1
    v_max, a_max = (
        np.ascontiguousarray(np.broadcast_to(np.asarray(x, float), (M,))) for x in (v_max, a_max)
    )
    lo = np.full(M, T_MIN)
    if yaw_rate_max:
        lo = np.maximum(lo, np.abs(np.diff(unwrap_yaws(list(points[:, 3])))) / yaw_rate_max)

    # For a single leg the normalized path is fixed. Its unit-time peaks
    # give the shortest duration on the dense grid without any SQP steps.
    if M == 1:
        v, a = segment_peaks(w, np.ones(1))
        Tf = np.maximum(lo, _stretch(v, a, v_max, a_max))
        return TimeAllocation(
            Tf, True, "Single leg", 1.0, v / Tf, a / Tf**2, time.perf_counter() - t0
        )

    # Start from distance, then adjust using measured peaks.
    dist = np.linalg.norm(np.diff(w, axis=0), axis=1)
    T0 = np.maximum(lo, np.maximum(1.5 * dist / v_max, np.sqrt(6.0 * dist / a_max)))
    T0 = np.maximum(lo, T0 * _stretch(*segment_peaks(w, T0), v_max, a_max))

    Tf = _active_sqp(w, T0, lo, v_max, a_max)
    if Tf is not None:
        ok, status = True, "Active-set SQP converged"
    else:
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

        ok, status = bool(res.success), f"SLSQP: {res.message}"
        Tf = np.maximum(lo, res.x) if ok else T0
    # Uniform stretching leaves the normalized polynomials unchanged.
    v, a = segment_peaks(w, Tf)
    k = max(1.0, _stretch(v, a, v_max, a_max))
    Tf *= k
    v /= k
    a /= k**2
    return TimeAllocation(Tf, ok, status, k, v, a, time.perf_counter() - t0)
