"""Minimum-snap trajectory through keyframes.

Makes a smooth path through keyframes (x, y, z, yaw), starting and ending at rest
Position is one 7-deg polynomial per leg minimizing the integral of snap^2
yaw is cubic per leg minimizing (d^2/dt^2 yaw)^2
Leg times T come from the mission or min_snap_time.optimize_times

With fixed leg times, the optimality conditions give a banded linear system.

Adapted from:
D. Mellinger, V. Kumar, "Minimum Snap Trajectory Generation and Control for
Quadrotors", ICRA 2011.
"""

from __future__ import annotations

import math
from functools import lru_cache
from typing import Literal

import numpy as np
from numpy.polynomial import polynomial as P
from pydantic import BaseModel, Field, PositiveFloat, model_validator
from scipy.linalg.lapack import dgbtrf, dgbtrs

from iarc_flight.trajectories.base import Trajectory, TrajectoryPoint


class Keyframe(BaseModel):
    """Local NED target, T and mode describe the leg flown to reach it."""

    x: float  # m
    y: float  # m
    z: float  # m
    yaw: float  # rad
    T: float | None = Field(default=None, gt=0)  # s, required unless time_optimal
    mode: str | None = None  # key into v_max / a_max; required if time_optimal


class MinSnapConfig(BaseModel):
    type: Literal["min_snap"] = "min_snap"
    keyframes: list[Keyframe] = Field(min_length=1)
    time_optimal: bool = False  # choose T as short as v_max / a_max allow
    v_max: dict[str, PositiveFloat] = {}  # m/s per mode, e.g. {move: 4, scan: 1.5}
    a_max: dict[str, PositiveFloat] = {}  # m/s^2 per mode
    yaw_rate_max: float = Field(default=math.pi / 2, gt=0)  # rad/s, lower-bounds each T

    @model_validator(mode="after")
    def _check(self) -> MinSnapConfig:
        if self.time_optimal:
            self.limits()
        elif any(kf.T is None for kf in self.keyframes):
            raise ValueError("every keyframe needs T unless time_optimal: true")
        return self

    def limits(self) -> tuple[np.ndarray, np.ndarray]:
        """Per-leg limits"""
        for i, kf in enumerate(self.keyframes):
            mode = kf.mode
            if mode is None or mode not in self.v_max or mode not in self.a_max:
                raise ValueError(f"keyframe {i} mode {mode!r} needs an entry in v_max and a_max")
        v_max = np.array([self.v_max[kf.mode] for kf in self.keyframes if kf.mode is not None])
        a_max = np.array([self.a_max[kf.mode] for kf in self.keyframes if kf.mode is not None])
        return v_max, a_max

    def build(self, start: np.ndarray, yaw: float) -> MinSnap:
        return MinSnap(self, start, yaw)


@lru_cache(maxsize=16)
def _derivative_system(M: int, r: int):
    """Build the fixed equation layout and normalized-time basis entries."""
    n = 2 * r
    leg = np.arange(M)
    base = leg * n
    low = np.arange(1, r)
    high = np.arange(r, n - 1)

    # Each leg owns start conditions, two position equations, then end conditions.
    # At interior knots the preceding leg owns continuity orders 1..r-1, and the
    # following leg owns orders r..2r-2. At the boundaries, orders 1..r-1 are zero.
    start = np.full((M, n - 1), -1)
    end = np.full_like(start, -1)
    start[:, 0], end[:, 0] = base + r - 1, base + r
    start[0, low], end[-1, low] = low - 1, base[-1] + r + low
    end[:-1, low] = start[1:, low] = base[:-1, None] + r + low
    end[:-1, high] = start[1:, high] = base[1:, None] + high - r

    start_leg, start_order = np.nonzero(start >= 0)
    start_sign = np.where((start_leg > 0) & (start_order > 0), -1, 1)
    start_basis = np.array([math.factorial(m) for m in range(n - 1)])
    start_values = start_sign * start_basis[start_order]
    end_order, end_coeff = np.triu_indices(n - 1, m=n)
    end_leg, entry = np.nonzero(end[:, end_order] >= 0)
    end_values = np.array([math.perm(j, m) for m, j in zip(end_order, end_coeff)])
    end_order, end_coeff = end_order[entry], end_coeff[entry]

    rows = np.concatenate((start[start_leg, start_order], end[end_leg, end_order]))
    cols = np.concatenate((base[start_leg] + start_order, base[end_leg] + end_coeff))
    legs = np.concatenate((start_leg, end_leg))
    orders = np.concatenate((start_order, end_order))
    values = np.concatenate((start_values, end_values[entry]))
    bandwidth = int(np.abs(rows - cols).max())
    return rows, cols, legs, orders, values, bandwidth


def _solve_min_derivative(
    w: np.ndarray, T: np.ndarray, r: int, *, gradient: bool = False
) -> tuple[np.ndarray, np.ndarray | None]:
    """Solve the minimum-derivative problem, optionally differentiating over leg times.

    Integration by parts gives continuity of derivatives r through 2r-2 at each
    interior knot: the position there is fixed and variations of derivatives 1
    through r-1 are free. Together with the waypoint and rest conditions this
    determines the minimizing degree-(2r-1) polynomials directly.
    """
    M, D, n = len(T), w.shape[1], 2 * r
    rows, cols, legs, orders, values, bw = _derivative_system(M, r)
    T = np.asarray(T, dtype=float)
    entries = values * T[legs] ** -orders
    # LAPACK stores A[i, j] at [2*bw + i - j, j], including space for LU fill.
    band = np.zeros((3 * bw + 1, M * n), order="F")
    band[2 * bw + rows - cols, cols] = entries
    rhs = np.zeros((M * n, D), order="F")
    rhs[r - 1 :: n] = w[:-1]
    rhs[r :: n] = w[1:]
    lu, pivots, info = dgbtrf(band, bw, bw, overwrite_ab=True)
    if info != 0:
        raise np.linalg.LinAlgError(f"Minimum-derivative factorization failed (LAPACK {info})")

    c, _ = dgbtrs(lu, bw, bw, rhs, pivots, overwrite_b=True)
    if not gradient:
        return c.reshape(M, n, D), None

    # A(T)c = rhs, so A dc/dT_j = -(dA/dT_j)c. Each entry depends on one leg.
    d_rhs = np.zeros((M * n, M, D))
    factors = orders * entries / T[legs]
    np.add.at(d_rhs, (rows, legs), factors[:, None] * c[cols])
    dc, _ = dgbtrs(lu, bw, bw, d_rhs.reshape(M * n, M * D), pivots)
    return c.reshape(M, n, D), dc.reshape(M, n, M, D).transpose(0, 1, 3, 2)


def solve_min_derivative(w: np.ndarray, T: np.ndarray, r: int) -> np.ndarray:
    """Coeffs (M, 2r, D); leg k is sum_i c[k, i] s^i with s = (t - t_k) / T_k. r=4: snap."""
    c, _ = _solve_min_derivative(w, T, r)
    return c


def unwrap_yaws(yaws: list[float]) -> np.ndarray:
    """Shift each yaw by 2 pi to within pi of the previous one (never turn the long way)."""
    out = [yaws[0]]
    for y in yaws[1:]:
        out.append(out[-1] + (y - out[-1] + math.pi) % (2 * math.pi) - math.pi)
    return np.array(out)


class PiecewisePolynomial:
    def __init__(self, coeffs: np.ndarray, T: np.ndarray) -> None:
        self.c, self.T, self.knots = coeffs, T, np.r_[0.0, np.cumsum(T)]
        self._d: dict[int, np.ndarray] = {}

    def _derivative(self, m: int) -> np.ndarray:
        if m not in self._d:
            self._d[m] = P.polyder(self.c, m, axis=1)
        return self._d[m]

    def __call__(self, t: float, m: int = 0) -> np.ndarray:
        """m-th time derivative at t (clamped to the trajectory)."""
        t = min(max(t, 0.0), self.knots[-1])
        k = min(np.searchsorted(self.knots, t, side="right") - 1, len(self.T) - 1)
        s = (t - self.knots[k]) / self.T[k]
        return P.polyval(s, self._derivative(m)[k]) / self.T[k] ** m

    def peak(self, m: int, per_segment: int = 50) -> float:
        """Largest norm of the m-th time derivative, sampled per_segment times on every leg."""
        s = np.linspace(0.0, 1.0, per_segment)
        values = P.polyval(s, self._derivative(m).swapaxes(0, 1))  # (leg, dimension, sample)
        peaks = np.linalg.norm(values, axis=1).max(axis=1) / self.T**m
        return float(peaks.max())


class MinSnap(Trajectory):
    def __init__(self, c: MinSnapConfig, start: np.ndarray, yaw: float) -> None:
        kfs = c.keyframes
        self.keyframes = np.vstack([start[:3], [[kf.x, kf.y, kf.z] for kf in kfs]])  # (M+1, 3)
        yaws = unwrap_yaws([yaw] + [kf.yaw for kf in kfs])
        self.time_allocation = None
        if c.time_optimal:
            # lazy: min_snap_time imports this module
            from iarc_flight.trajectories.min_snap_time import optimize_times

            pts = np.column_stack([self.keyframes, yaws])
            self.time_allocation = optimize_times(pts, *c.limits(), c.yaw_rate_max)
            T = self.durations = self.time_allocation.durations
        else:
            T = self.durations = np.array([kf.T for kf in kfs])
        self.position = PiecewisePolynomial(solve_min_derivative(self.keyframes, T, 4), T)
        self.yaw = PiecewisePolynomial(solve_min_derivative(yaws[:, None], T, 2), T)
        self.total_time = float(self.position.knots[-1])
        if self.time_allocation is not None:
            self.max_speed = float(self.time_allocation.peak_speed.max())
            self.max_accel = float(self.time_allocation.peak_accel.max())
        else:
            self.max_speed, self.max_accel = (self.position.peak(m) for m in (1, 2))

    def done(self, t: float) -> bool:
        return t >= self.total_time

    def sample(self, t: float) -> TrajectoryPoint:  # past the end: last keyframe, at rest
        p = self.position
        return TrajectoryPoint(p(t), p(t, 1), p(t, 2), float(self.yaw(t)[0]))
