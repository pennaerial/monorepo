from __future__ import annotations

import math
from collections.abc import Sequence
from typing import Literal

import numpy as np
from pydantic import Field

from iarc_flight.controllers.base import Controller, ControllerConfigBase, DronePrediction
from iarc_flight.trajectories.base import Trajectory, TrajectoryPoint


class QuickMPCConfig(ControllerConfigBase):
    type: Literal["quick_mpc"] = "quick_mpc"
    dt: float = Field(default=0.1, gt=0)  # s, matches the 10 Hz mode update
    horizon: int = Field(default=20, ge=1)  # steps, so 2 s ahead
    max_tilt_deg: float = Field(default=30.0, gt=0, lt=90)  # sets the horizontal accel limit
    max_vertical_accel: float = Field(default=4.0, gt=0)  # m/s^2
    max_speed: float = Field(default=3.0, gt=0)  # m/s per axis
    position_weight: float = Field(default=10.0, ge=0)
    # Per axis (x, y, z), overrides position_weight
    position_weights: tuple[float, float, float] | None = None
    velocity_weight: float = Field(default=1.0, ge=0)
    accel_weight: float = Field(default=0.5, ge=0)

    def build(self) -> QuickMPCController:
        return QuickMPCController(self)


class QuickMPCController(Controller):
    """MPCController's problem (same model, cost and limits)
    - The planned states are linear in the planned accelerations U, so the MPC is a QP in U
      alone. Only its linear term and bounds change between steps, so the QP is set up once
      and DAQP re-solves it, warm-started.
    - The reference is sampled once per grid point (multiples of dt) and interpolated linearly
      in between, instead of `horizon` fresh samples every step (a few mm off on our paths).
    """

    def __init__(self, c: QuickMPCConfig) -> None:
        import daqp  # only needed when a mission uses quick_mpc

        self.c = c
        n, dt = c.horizon, c.dt

        # One step of state x = [position, velocity] under constant acceleration u: Ax + Bu
        eye, zero = np.eye(3), np.zeros((3, 3))
        A = np.block([[eye, dt * eye], [zero, eye]])
        self.B = np.vstack([0.5 * dt**2 * eye, dt * eye])

        # The planned states x_1..x_n, stacked: X = coast_map @ x0 + G @ U, where
        # x_k = A^k x0 + sum_{j<k} A^(k-1-j) B u_j
        A_pow = [np.linalg.matrix_power(A, k) for k in range(n)]
        self.coast_map = np.vstack([A @ P for P in A_pow])  # X when every u is zero
        G = np.zeros((6 * n, 3 * n))
        for k in range(n):
            for j in range(k + 1):
                G[6 * k : 6 * k + 6, 3 * j : 3 * j + 3] = A_pow[k - j] @ self.B

        # Cost |X - ref|_W^2 + accel_weight |U|^2 = 1/2 U'HU + f'U + const,
        # with f = cost_gradient @ (coast - ref), the only part that changes between steps
        position_weights = c.position_weights or (c.position_weight,) * 3
        W = np.kron(np.eye(n), np.diag([*position_weights] + [c.velocity_weight] * 3))
        self.cost_gradient = 2 * G.T @ W
        H = 2 * (G.T @ W @ G + c.accel_weight * np.eye(3 * n))

        # Limits: |u| <= accel_limit bounds U directly; |v| <= max_speed bounds the velocity
        # rows of G @ U, shifted by the coasting velocities (see _bounds)
        self.velocity_rows = np.arange(6 * n).reshape(n, 6)[:, 3:].ravel()
        a_xy = 9.81 * np.tan(np.deg2rad(c.max_tilt_deg))
        self.accel_limit = np.tile([a_xy, a_xy, c.max_vertical_accel], n)
        self.solver = daqp.Model()
        self.solver.setup(H, np.zeros(3 * n), G[self.velocity_rows], *self._bounds(np.zeros(6 * n)))

        self.trajectory: Trajectory | None = None  # the trajectory the grid samples belong to
        self.grid: dict[int, np.ndarray] = {}  # grid index k -> [position, velocity, yaw] at k dt

    def reset(self) -> None:
        self.failed = False
        self.trajectory = None
        self.grid = {}

    def _bounds(self, coast: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        """Upper and lower bounds on [U, velocity rows of G @ U], given the coasting states."""
        v_max = self.c.max_speed
        v_coast = coast[self.velocity_rows]
        upper = np.r_[self.accel_limit, v_max - v_coast]
        lower = np.r_[-self.accel_limit, -v_max - v_coast]
        return upper, lower

    def _reference(self, trajectory: Trajectory, t: float) -> tuple[np.ndarray, float]:
        """[position, velocity] at t + dt .. t + n dt, flattened, and the yaw at t."""
        n, dt = self.c.horizon, self.c.dt
        k0, frac = divmod(t / dt, 1.0)  # t is frac of the way from grid point k0 to k0 + 1
        k0 = int(k0)
        # Keep the samples still in the window; a new trajectory starts a fresh grid
        cached = self.grid if trajectory is self.trajectory else {}
        self.trajectory = trajectory
        self.grid = {
            k: cached[k] if k in cached else _sample(trajectory, k * dt)
            for k in range(k0, k0 + n + 2)
        }
        g = np.array(list(self.grid.values()))  # rows are grid points k0 .. k0 + n + 1
        ref = (1 - frac) * g[1:-1, :6] + frac * g[2:, :6]
        yaw0, yaw1 = g[0, 6], g[1, 6]
        return ref.ravel(), _wrap(yaw0 + frac * _wrap(yaw1 - yaw0))

    def step(
        self,
        state: np.ndarray,
        trajectory: Trajectory,
        t: float,
        *,
        drones: Sequence[DronePrediction] = (),
    ) -> TrajectoryPoint:
        if not np.all(np.isfinite(state)):
            self.failed = True
            return trajectory.sample(t)  # fall back to the raw reference
        ref, yaw = self._reference(trajectory, t)
        coast = self.coast_map @ state
        upper, lower = self._bounds(coast)
        self.solver.update(f=self.cost_gradient @ (coast - ref), bupper=upper, blower=lower)
        U, _, exitflag, _ = self.solver.solve()
        if exitflag < 0:  # no plan within the limits, e.g. already far above max_speed
            self.failed = True
            return trajectory.sample(t)
        self.failed = False
        accel = U[:3]  # the first planned acceleration, flown now
        x1 = coast[:6] + self.B @ accel  # the planned state one step ahead
        return TrajectoryPoint(x1[:3], x1[3:], accel, yaw)


def _wrap(angle: float) -> float:
    """Angle in [-pi, pi)."""
    return (angle + math.pi) % (2 * math.pi) - math.pi


def _sample(trajectory: Trajectory, t: float) -> np.ndarray:
    p = trajectory.sample(t)
    return np.r_[p.position, p.velocity, p.yaw]
