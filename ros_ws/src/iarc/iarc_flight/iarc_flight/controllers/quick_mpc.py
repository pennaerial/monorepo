from __future__ import annotations

import math
from typing import Literal

import numpy as np

from iarc_flight.controllers.base import Controller
from iarc_flight.controllers.mpc import MPCConfig
from iarc_flight.trajectories.base import Trajectory, TrajectoryPoint


class QuickMPCConfig(MPCConfig):
    type: Literal["quick_mpc"] = "quick_mpc"  # type: ignore[assignment]

    def build(self) -> QuickMPCController:
        return QuickMPCController(self)


class QuickMPCController(Controller):
    """
    MPCController's problem (same model, cost and limits), solved in under a millisecond:

    - The planned states are linear in the accelerations, so the problem is a
      QP in U alone. Only its linear term and the speed bounds change between steps, so the QP
      is set up once and DAQP re-solves it, warm-started.
    - The trajectory is sampled once per grid point (multiples of dt) and interpolated linearly
      in between, instead of `horizon` samples every step (a few mm off on our paths).
    """

    def __init__(self, c: QuickMPCConfig) -> None:
        import daqp  # only needed when a mission uses quick_mpc

        self.c = c
        n, dt = c.horizon, c.dt
        eye, zero = np.eye(3), np.zeros((3, 3))
        A = np.block([[eye, dt * eye], [zero, eye]])
        self.B = np.vstack([0.5 * dt**2 * eye, dt * eye])

        # x_k = A^k x0 + sum_{j<k} A^(k-1-j) B u_j for k = 1..n, stacked as X = Phi x0 + G U
        powers = [np.linalg.matrix_power(A, k) for k in range(n)]
        self.Phi = np.vstack([A @ P for P in powers])
        G = np.zeros((6 * n, 3 * n))
        for k in range(n):
            for j in range(k + 1):
                G[6 * k : 6 * k + 6, 3 * j : 3 * j + 3] = powers[k - j] @ self.B

        # Cost |X - ref|_W^2 + accel_weight |U|^2 = 1/2 U'HU + (GtW (Phi x0 - ref))'U + const
        position = c.position_weights or (c.position_weight,) * 3
        W = np.kron(np.eye(n), np.diag([*position] + [c.velocity_weight] * 3))
        self.GtW = 2 * G.T @ W
        H = 2 * (G.T @ W @ G + c.accel_weight * np.eye(3 * n))

        # Limits: |u| <= u_max as bounds on U, |v| <= max_speed on the velocity rows of X
        self.velocity_rows = np.arange(6 * n).reshape(n, 6)[:, 3:].ravel()
        a_xy_max = 9.81 * np.tan(np.deg2rad(c.max_tilt_deg))
        self.u_max = np.tile([a_xy_max, a_xy_max, c.max_vertical_accel], n)
        self.solver = daqp.Model()
        self.solver.setup(H, np.zeros(3 * n), G[self.velocity_rows], *self._bounds(np.zeros(6 * n)))

        self.trajectory: Trajectory | None = None
        self.grid: dict[int, np.ndarray] = {}  # grid index -> [position, velocity, yaw]

    def _bounds(self, coast: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        """Upper and lower bounds on [U, velocities from U], given the states with U = 0."""
        v = self.c.max_speed
        v_coast = coast[self.velocity_rows]
        return np.r_[self.u_max, v - v_coast], np.r_[-self.u_max, -v - v_coast]

    def _reference(self, trajectory: Trajectory, t: float) -> tuple[np.ndarray, float]:
        """[position, velocity] at t + dt .. t + n dt, flattened, and the yaw at t."""
        n, dt = self.c.horizon, self.c.dt
        j, s = divmod(t / dt, 1.0)  # t is s of the way from grid point j to j + 1
        j = int(j)
        old = self.grid if trajectory is self.trajectory else {}
        self.trajectory = trajectory
        self.grid = {
            k: old[k] if k in old else _sample(trajectory, k * dt) for k in range(j, j + n + 2)
        }
        g = np.array(list(self.grid.values()))
        ref = (1 - s) * g[1:-1, :6] + s * g[2:, :6]
        yaw0, yaw1 = g[0, 6], g[1, 6]
        return ref.ravel(), _wrap(yaw0 + s * _wrap(yaw1 - yaw0))

    def step(self, state: np.ndarray, trajectory: Trajectory, t: float) -> TrajectoryPoint:
        if not np.all(np.isfinite(state)):
            return trajectory.sample(t)  # fall back to the raw reference
        ref, yaw = self._reference(trajectory, t)
        coast = self.Phi @ state  # the planned states if every acceleration were zero
        upper, lower = self._bounds(coast)
        self.solver.update(f=self.GtW @ (coast - ref), bupper=upper, blower=lower)
        U, _, exitflag, _ = self.solver.solve()
        if exitflag < 0:  # no plan within the limits, e.g. already far above max_speed
            return trajectory.sample(t)
        u0 = U[:3]
        x1 = coast[:6] + self.B @ u0  # planned state one step ahead
        return TrajectoryPoint(x1[:3], x1[3:], u0, yaw)


def _wrap(angle: float) -> float:
    return (angle + math.pi) % (2 * math.pi) - math.pi


def _sample(trajectory: Trajectory, t: float) -> np.ndarray:
    p = trajectory.sample(t)
    return np.r_[p.position, p.velocity, p.yaw]
