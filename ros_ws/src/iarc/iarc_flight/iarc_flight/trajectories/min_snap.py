"""Minimum-snap trajectory through keyframes.

Makes a smooth path through keyframes (x, y, z, yaw), starting and ending at rest
Position is one 7-deg polynomial per leg minimizing the integral of snap^2
yaw is cubic per leg minimizing (d^2/dt^2 yaw)^2
Leg times T come from the mission or min_snap_time.optimize_times

With fixed leg times, solve for the interior waypoint derivatives by banded Cholesky.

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
from scipy.linalg.lapack import dpbtrf, dpbtrs

from iarc_flight.trajectories.base import Trajectory, TrajectoryPoint

try:
    from iarc_flight.trajectories import _min_snap_native as _native
except ImportError:
    _native = None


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


@lru_cache(maxsize=8)
def _hermite(r: int):
    """Unit-time basis for [displacement, left derivatives, right derivatives].

    The left basis for derivative j is s^j/j! times (1-s)^r times the
    truncated series of (1-s)^-r. Mirror it for the right basis. This
    avoids inverting an ill-conditioned Vandermonde matrix at startup.
    """
    n = 2 * r
    H = np.zeros((n, n - 1))
    for j in range(r):
        # Build s^j (1-s)^r sum_k binom(r+k-1,k) s^k, exactly in integers.
        left = [0] * n
        for k in range(r - j):
            for i in range(r + 1):
                left[i + j + k] += (-1) ** i * math.comb(r, i) * math.comb(r + k - 1, k)
        right = [
            (-1) ** (j + i) * sum(math.comb(k, i) * left[k] for k in range(i, n)) for i in range(n)
        ]
        if j:
            H[:, j] = np.array(left) / math.factorial(j)
        H[:, r + j - 1 if j else 0] = np.array(right) / math.factorial(j)

    # Integration by parts gives the cost gradient at endpoint derivative i
    # as +/- 2 (-1)^(r-1-i) p^(2r-1-i). Drop the common factor of two.
    orders = np.tile(np.arange(1, r), 2)
    Q = np.empty((len(orders), n - 1))
    for row, i in enumerate(orders):
        m = n - 1 - i
        sign = (-1) ** int(r - 1 - i)
        if row < r - 1:
            Q[row] = -sign * math.factorial(m) * H[m]
        else:
            # Time reversal swaps endpoints and negates displacement.
            mirror = Q[row - r + 1]
            Q[row, 0] = -((-1) ** int(i)) * mirror[0]
            Q[row, 1:] = np.roll(mirror[1:], r - 1) * (-1.0) ** (orders + i)
    # T exponents of the physical gradient terms are i+j-(2r-1).
    dQ = Q * (orders[:, None] + np.r_[0, orders] - (n - 1))
    return H, Q, dQ, orders


@lru_cache(maxsize=16)
def _band_layout(r: int):
    """Two lookup tables for the lower Cholesky band, repeated at each knot."""
    _, Q, _, orders = _hermite(r)
    p = r - 1
    # Column j at knot k couples to that knot and the next. Its own block
    # receives the right end of leg k-1 and the left end of leg k.
    prev = np.zeros((p, 2 * p))
    curr = np.zeros_like(prev)
    power = np.zeros_like(prev, dtype=int)
    for j in range(p):
        for i in range(j, 2 * p):
            power[j, i - j] = 2 * r - 1 - orders[i] - orders[j]
            curr[j, i - j] = Q[i, 1 + j]
            if i < p:
                prev[j, i - j] = Q[p + i, 1 + p + j]
    return power, prev, curr


def _solve_endpoints(w: np.ndarray, T: np.ndarray, r: int, *, gradient=False):
    """Normalized Hermite data and optionally its Jacobian with respect to T."""
    M, D, p = len(T), w.shape[1], r - 1
    _, Q, dQ, orders = _hermite(r)
    if _native is not None:
        if r == 4 and D == 3:
            return _native.position(w, T, Q, dQ, gradient)
        if r == 2 and D == 1:
            return _native.yaw(w, T, Q, dQ, gradient)
    data = np.zeros((M, 2 * p + 1, D))
    np.subtract(w[1:], w[:-1], out=data[:, 0])
    if M == 1 or p == 0:
        return data, np.zeros((*data.shape, M)) if gradient else None

    # Inverse powers are shared by the matrix, the load and its derivative.
    inv = np.empty((M, 2 * r))
    inv[:, 0] = 1
    inv[:, 1:] = (1.0 / T)[:, None]
    np.cumprod(inv, axis=1, out=inv)
    power, prev, curr = _band_layout(r)
    factors = inv[:, power]
    band = (factors[:-1] * prev + factors[1:] * curr).reshape(-1, 2 * p).T
    chol, info = dpbtrf(band, lower=1, overwrite_ab=True)
    if info:
        raise np.linalg.LinAlgError(f"Endpoint Cholesky failed (LAPACK {info})")

    def solve(rhs):
        x, info = dpbtrs(chol, rhs, lower=1, overwrite_b=True)
        if info:
            raise np.linalg.LinAlgError(f"Endpoint solve failed (LAPACK {info})")
        return x

    load = (-Q[:, 0] * inv[:, 2 * r - 1 - orders])[:, :, None] * data[:, :1]
    rhs = load[:-1, p:] + load[1:, :p]
    u = solve(rhs.reshape(-1, D)).reshape(M - 1, p, D)
    scale = T[:, None] ** np.arange(1, r)
    data[1:, 1:r] = u * scale[1:, :, None]
    data[:-1, r:] = u * scale[:-1, :, None]
    if not gradient:
        return data, None

    # Differentiate K u = b. Each T_j touches at most two adjacent knots.
    local = -(dQ @ data) * inv[:, 2 * r - orders, None]
    drhs = np.zeros((M - 1, p, D, M), order="C")
    k = np.arange(M - 1)
    drhs[k, :, :, k] = local[:-1, p:]
    drhs[k, :, :, k + 1] = local[1:, :p]
    du = solve(drhs.reshape(-1, D * M)).reshape(M - 1, p, D, M)
    ddata = np.zeros((*data.shape, M))
    ddata[1:, 1:r] = du * scale[1:, :, None, None]
    ddata[:-1, r:] = du * scale[:-1, :, None, None]
    # Converting physical knot derivatives to s derivatives also depends on T.
    legs = np.arange(M)
    ddata[legs, 1:, :, legs] += data[:, 1:] * (orders / T[:, None])[:, :, None]
    return data, ddata


def solve_min_derivative(w: np.ndarray, T: np.ndarray, r: int) -> np.ndarray:
    """Coeffs (M, 2r, D) in increasing powers of normalized leg time."""
    data, _ = _solve_endpoints(w, np.asarray(T, float), r)
    c = _hermite(r)[0] @ data
    c[:, 0] = w[:-1]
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

    def _locate(self, t: float):
        t = min(max(t, 0.0), self.knots[-1])
        k = min(np.searchsorted(self.knots, t, side="right") - 1, len(self.T) - 1)
        return k, float((t - self.knots[k]) / self.T[k])

    def __call__(self, t: float, m: int = 0) -> np.ndarray:
        """m-th time derivative at t (clamped to the trajectory)."""
        k, s = self._locate(t)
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
        # Both polynomials share the same knots. Evaluate all three position
        # rows in one product, reusing the first four powers for yaw.
        k, s = self.position._locate(t)
        t_leg = self.durations[k]
        s2, s3 = s * s, s * s * s
        s4, s5, s6 = s2 * s2, s2 * s3, s3 * s3
        basis = np.array(
            [
                [1.0, s, s2, s3, s4, s5, s6, s6 * s],
                [0.0, 1.0, 2 * s, 3 * s2, 4 * s3, 5 * s4, 6 * s5, 7 * s6],
                [0.0, 0.0, 2.0, 6 * s, 12 * s2, 20 * s3, 30 * s4, 42 * s5],
            ]
        )
        p, v, a = basis @ self.position.c[k]
        yaw = float(basis[0, :4] @ self.yaw.c[k, :, 0])
        return TrajectoryPoint(p, v / t_leg, a / (t_leg * t_leg), yaw)
