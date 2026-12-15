from __future__ import annotations

from typing import Literal

import numpy as np
from pydantic import ConfigDict, model_validator

from iarc_flight.controllers.base import Controller
from iarc_flight.controllers.mpc import MPCConfig
from iarc_flight.trajectories.base import Trajectory, TrajectoryPoint


class CBFMPCConfig(MPCConfig):
    # Typo like "hmin:" must fail at mission load, not fly with the default floor
    model_config = ConfigDict(extra="forbid")
    type: Literal["cbf_mpc"] = "cbf_mpc"
    # CBF parameters in addition to the MPC parameters
    h_min: float = 0.5  # m, lowest allowed height above the takeoff point
    floor_alpha: float = 4.0  # 1/s, max descent speed = floor_alpha * margin
    # Cost per meter of slack, large rho -> floor rule only bends when no plan feasible
    rho: float = 1000.0

    @property
    def gamma_g(self) -> float:
        """Per-step gamma_g, each step the floor margin may shrink by at most this fraction."""
        return self.floor_alpha * self.dt

    @model_validator(mode="after")
    def _check_gamma(self) -> CBFMPCConfig:
        if not 0.0 < self.gamma_g <= 1.0:
            raise ValueError(f"floor_alpha * dt = {self.gamma_g:.3f} must be in (0, 1]")
        return self

    def build(self) -> CBFMPCController:
        return CBFMPCController(self)


class CBFMPCController(Controller):
    """
    Linear MPC on a double integrator: state is position + velocity, input is acceleration.
    Plans `horizon` steps along the trajectory within the limits and sends PX4 the first step.
    """

    def __init__(self, c: CBFMPCConfig) -> None:
        import cvxpy as cp  # only needed when a mission uses MPC

        self.c = c
        n, dt = c.horizon, c.dt
        eye, zero = np.eye(3), np.zeros((3, 3))
        A = np.block([[eye, dt * eye], [zero, eye]])
        B = np.vstack([0.5 * dt**2 * eye, dt * eye])

        self.x0 = cp.Parameter(6)
        self.ref = cp.Parameter((6, n + 1))
        self.x = cp.Variable((6, n + 1))
        self.u = cp.Variable((3, n))

        position = c.position_weights or (c.position_weight,) * 3
        w = np.sqrt([*position] + [c.velocity_weight] * 3).reshape(6, 1)
        tracking = cp.sum_squares(cp.multiply(w, self.x - self.ref))
        cost = tracking + c.accel_weight * cp.sum_squares(self.u)
        a_xy_max = 9.81 * np.tan(np.deg2rad(c.max_tilt_deg))
        constraints = [self.x[:, 0] == self.x0]
        for k in range(n):
            constraints += [
                self.x[:, k + 1] == A @ self.x[:, k] + B @ self.u[:, k],
                cp.abs(self.u[:2, k]) <= a_xy_max,
                cp.abs(self.u[2, k]) <= c.max_vertical_accel,
                cp.abs(self.x[3:, k + 1]) <= c.max_speed,
            ]
        self.problem = cp.Problem(cp.Minimize(cost), constraints)
        self.solver = cp.OSQP

        # The first solve compiles the problem and is slow, so do it before flight
        self._solve(np.zeros(6), np.zeros((6, n + 1)))

    def _solve(self, state: np.ndarray, ref: np.ndarray) -> bool:
        self.x0.value, self.ref.value = state, ref
        self.problem.solve(solver=self.solver, warm_start=True)
        return self.problem.status in ("optimal", "optimal_inaccurate")

    def step(self, state: np.ndarray, trajectory: Trajectory, t: float) -> TrajectoryPoint:
        points = [trajectory.sample(t + k * self.c.dt) for k in range(self.c.horizon + 1)]
        ref = np.array([np.concatenate([p.position, p.velocity]) for p in points]).T
        if not np.all(np.isfinite(state)) or not self._solve(state, ref):
            return points[0]  # fall back to the raw reference
        x1 = self.x.value[:, 1]  # planned state one step ahead
        return TrajectoryPoint(x1[:3], x1[3:], self.u.value[:, 0], points[0].yaw)
