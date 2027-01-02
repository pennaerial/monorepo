from __future__ import annotations

from collections.abc import Sequence
from typing import Literal

import numpy as np
from pydantic import BaseModel, Field

from iarc_flight.controllers.base import Controller, DronePrediction
from iarc_flight.trajectories.base import Trajectory, TrajectoryPoint


class MPCConfig(BaseModel):
    type: Literal["mpc"] = "mpc"
    dt: float = 0.1  # s, matches the 10 Hz mode update
    horizon: int = 20  # steps, so 2 s ahead
    max_tilt_deg: float = 30.0  # sets the horizontal accel limit
    max_vertical_accel: float = 4.0  # m/s^2
    max_speed: float = 3.0  # m/s per axis
    position_weight: float = 10.0
    # Per axis (x, y, z), overrides position_weight
    position_weights: tuple[float, float, float] | None = None
    velocity_weight: float = 1.0
    accel_weight: float = 0.5
    # Cost of changing the acceleration command between steps ((m/s^3)^2), smooths sudden swerves.
    # 0 leaves the problem exactly as without it
    jerk_weight: float = Field(default=0.0, ge=0.0)

    def build(self) -> MPCController:
        return MPCController(self)


class MPCController(Controller):
    """
    Linear MPC on a double integrator: state is position + velocity, input is acceleration.
    Plans `horizon` steps along the trajectory within the limits and sends PX4 the first step.
    """

    def __init__(self, c: MPCConfig) -> None:
        import cvxpy as cp  # Only needed when a mission uses MPC

        self.c = c
        n = c.horizon

        self.x0 = cp.Parameter(6)
        self.ref = cp.Parameter((6, n + 1))
        self.x = cp.Variable((6, n + 1))
        self.u = cp.Variable((3, n))
        self.u_prev = cp.Parameter(3, value=np.zeros(3))  # Last acceleration command sent

        cost, constraints = self._cost_and_constraints()
        self.problem = cp.Problem(cp.Minimize(cost), constraints)
        self.solver = self._solver()

        # The first solve compiles the problem and is slow, so do it before flight
        self._solve(np.zeros(6), np.zeros((6, n + 1)))
        self.u_prev.value = np.zeros(3)  # Forget the warm-up's command, no command has been sent

    def _cost_and_constraints(self):
        """Build the tracking cost and constraints, allowing subclasses to extend this and add their own."""
        import cvxpy as cp  # Only needed when a mission uses MPC

        c = self.c
        n, dt = c.horizon, c.dt
        eye, zero = np.eye(3), np.zeros((3, 3))
        A = np.block([[eye, dt * eye], [zero, eye]])
        B = np.vstack([0.5 * dt**2 * eye, dt * eye])

        position = c.position_weights or (c.position_weight,) * 3
        w = np.sqrt([*position] + [c.velocity_weight] * 3).reshape(6, 1)
        tracking = cp.sum_squares(cp.multiply(w, self.x - self.ref))
        cost = tracking + c.accel_weight * cp.sum_squares(self.u)
        if c.jerk_weight > 0:
            # Jerk ~ change in acceleration per step / dt, starting from the command already sent
            jerk = cp.sum_squares(self.u[:, 0] - self.u_prev) + cp.sum_squares(
                cp.diff(self.u, axis=1)
            )
            cost += c.jerk_weight / dt**2 * jerk
        a_xy_max = 9.81 * np.tan(np.deg2rad(c.max_tilt_deg))
        constraints = [self.x[:, 0] == self.x0]
        for k in range(n):
            constraints += [
                self.x[:, k + 1] == A @ self.x[:, k] + B @ self.u[:, k],
                cp.abs(self.u[:2, k]) <= a_xy_max,
                cp.abs(self.u[2, k]) <= c.max_vertical_accel,
                cp.abs(self.x[3:, k + 1]) <= c.max_speed,
            ]
        return cost, constraints

    def _solver(self) -> str:
        """Solver for this problem, can be overridden by subclasses to use a different solver."""
        import cvxpy as cp  # Only needed when a mission uses MPC

        return cp.OSQP

    def _fallback(self, state: np.ndarray, points: list[TrajectoryPoint]) -> TrajectoryPoint:
        """Fallback to the raw reference trajectory if the MPC fails.
        Subclasses can override to return something else instead of the raw reference."""
        return points[0]

    def _solve(self, state: np.ndarray, ref: np.ndarray) -> bool:
        self.x0.value, self.ref.value = state, ref
        self.problem.solve(solver=self.solver, warm_start=True)
        solve_ok = self.problem.status in ("optimal", "optimal_inaccurate")
        if solve_ok:
            self.u_prev.value = self.u.value[:, 0].copy()  # The command step() sends
        return solve_ok

    def step(
        self,
        state: np.ndarray,
        trajectory: Trajectory,
        t: float,
        *,
        drones: Sequence[DronePrediction] = (),
    ) -> TrajectoryPoint:
        points = [trajectory.sample(t + k * self.c.dt) for k in range(self.c.horizon + 1)]
        ref = np.array([np.concatenate([p.position, p.velocity]) for p in points]).T
        if not np.all(np.isfinite(state)) or not self._solve(state, ref):
            return self._fallback(state, points)  # fall back to the raw reference
        x1 = self.x.value[:, 1]  # planned state one step ahead
        return TrajectoryPoint(x1[:3], x1[3:], self.u.value[:, 0], points[0].yaw)
