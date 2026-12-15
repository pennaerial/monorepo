from __future__ import annotations

from typing import Literal

import numpy as np
from pydantic import ConfigDict, model_validator

from iarc_flight.controllers.mpc import MPCConfig, MPCController
from iarc_flight.trajectories.base import TrajectoryPoint


class CBFMPCConfig(MPCConfig):
    # Typo like "hmin:" must fail at mission load, not fly with the default floor
    model_config = ConfigDict(extra="forbid")
    type: Literal["cbf_mpc"] = "cbf_mpc"

    # Floor CBF parameters in addition to the MPC parameters
    h_min: float = 0.5  # m, lowest allowed height above the takeoff point
    floor_alpha: float = 4.0  # 1/s, max descent speed = floor_alpha * margin
    # Cost per meter of slack, large rho -> floor rule only bends when no plan feasible
    rho: float = 1000.0

    # Drone CBF parameters in addition to the MPC parameters
    d_safe: float = 1.0  # m, minimum distance between drones
    drone_alpha: float = 4.0  # 1/s, max closing speed = drone_alpha * margin
    max_drones: int = 3  # Maximum number of drones to consider in the CBF constraints

    @property
    def gamma_g(self) -> float:
        """Per-step gamma_g, each step the floor margin may shrink by at most this fraction."""
        return self.floor_alpha * self.dt

    @model_validator(mode="after")
    def _check_gamma_g(self) -> CBFMPCConfig:
        if not 0.0 < self.gamma_g <= 1.0:
            raise ValueError(f"floor_alpha * dt = {self.gamma_g:.3f} must be in (0, 1]")
        return self

    @property
    def gamma_d(self) -> float:
        """Per-step gamma_d, each step the drone margin may shrink by at most this fraction."""
        return self.drone_alpha * self.dt

    @model_validator(mode="after")
    def _check_gamma_d(self) -> CBFMPCConfig:
        if not 0.0 < self.gamma_d <= 1.0:
            raise ValueError(f"drone_alpha * dt = {self.gamma_d:.3f} must be in (0, 1]")
        return self

    def build(self) -> CBFMPCController:
        return CBFMPCController(self)


class CBFMPCController(MPCController):
    """MPCController plus a control barrier function for the ground.
    The plan may approach h_min only as fast as floor_alpha allows."""

    def __init__(self, c: CBFMPCConfig) -> None:
        super().__init__(c)
        self._last_pos: np.ndarray | None = None  # Forget the warm-up's fake zero state

    def _cost_and_constraints(self):
        import cvxpy as cp  # Only import cvxpy if this controller is actually used

        cost, constraints = super()._cost_and_constraints()

        self.s_g = cp.Variable(self.c.horizon, nonneg=True)  # Slack for the ground barrier
        h_g = -self.x[2, :] - self.c.h_min  # Margin above the floor, per planned step

        # Add CBF Constraints: h_g[k+1] >= (1 - gamma_g) * h_g[k] - s_g[k]
        constraints += [h_g[1:] >= (1 - self.c.gamma_g) * h_g[:-1] - self.s_g]

        # Add CBF Costs
        cost += self.c.rho * cp.sum(self.s_g)  # Penalize slack in the cost

        return cost, constraints

    def _solver(self) -> str:
        import cvxpy as cp  # Only import cvxpy if this controller is actually used

        return cp.CLARABEL

    def _solve(self, state: np.ndarray, ref: np.ndarray) -> bool:
        """Like MPCController._solve, but records the position and turns a SolverError into a failed solve."""
        import cvxpy as cp  # Only import cvxpy if this controller is actually used

        self._last_pos = state[:3].copy()

        try:
            return super()._solve(state, ref)
        except cp.SolverError:
            return False

    def _fallback(self, state: np.ndarray, points: list[TrajectoryPoint]) -> TrajectoryPoint:
        """Hold the last good position (or the reference before any), never below the floor."""
        held = self._last_pos if self._last_pos is not None else points[0].position
        position = np.array(held, dtype=float)  # A copy, so the clamp can't edit the source
        position[2] = min(position[2], -self.c.h_min)  # NED: height >= h_min means z <= -h_min
        return TrajectoryPoint(position, np.zeros(3), np.zeros(3), points[0].yaw)
