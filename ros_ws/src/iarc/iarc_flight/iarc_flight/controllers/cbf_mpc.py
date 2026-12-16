from __future__ import annotations

from collections.abc import Sequence
from typing import Literal

import numpy as np
from pydantic import ConfigDict, Field, model_validator

from iarc_flight.controllers.base import DronePrediction
from iarc_flight.controllers.mpc import MPCConfig, MPCController
from iarc_flight.trajectories.base import Trajectory, TrajectoryPoint

# c for an unused drone slot
PARKED_C = -1000.0  # Wall 1 km away -> drone can fly anywhere with no violation


def predict_constant_velocity(q, w, dt: float, horizon: int) -> np.ndarray:
    """Predict another drone's positions over the horizon, assuming it keeps its current velocity.
    q: (3,) position in NED frame
    w: (3,) velocity in NED frame
    dt: seconds per step
    horizon: number of steps to predict
    returns: (3, horizon+1) positions in NED frame, including the current position"""
    q = np.asarray(q, dtype=float)
    w = np.asarray(w, dtype=float)
    return np.column_stack([q + k * dt * w for k in range(horizon + 1)])


def linearize_drone_cbf(
    p_nom,
    drone: DronePrediction,
    p_now,
    d_safe: float,
    rotation: float = 0.0,
    gps_error_scale: float = 0.0,
    max_accel: tuple[float, float] = (0.0, 0.0),
) -> tuple[np.ndarray, np.ndarray]:
    """Linearize the drone CBF constraint.
    Tangent-plane walls, one per plan step, linearized at the nominal plan.
    p_nom: (3, N+1) nominal planned positions for this drone
    drone: the other drone's predicted positions q (3, N+1), position errors and message age
    p_now: (3,) current position of this drone
    d_safe: minimum allowed distance between the drones
    rotation: angle in rad to turn each wall toward this drone's right (right-hand rule)
    gps_error_scale: how many of the drone's position errors (standard deviations) to stay clear of
    max_accel: (horizontal, vertical) m/s^2 it may have accelerated since its last message
    returns: (n, c) such that n^T x >= c is a linear approximation of ||x - q|| >= d_safe

    Margin: the other drone may really be anywhere in an ellipsoid around q, u_h wide and u_v
    tall, from its GPS error and from accelerating since its message. Each wall moves out by the
    farthest that ellipsoid reaches along n, so the guarantee below holds for all of it.

    Guaranteed: n stays a unit vector, so n.(p - q) <= ||p - q|| and any p behind a wall is at
    least d_safe from the other drone, wherever in its ellipsoid it is, whatever the rotation.
    Typical: the rotation tilts n away from the direction to p_nom, so at p_nom
    n.(p - q) = cos(rotation) * ||p - q||. A plan resting on the wall there passes at
    d_safe / cos(rotation)."""
    p_nom = np.asarray(p_nom, dtype=float)
    q_pred = np.asarray(drone.q, dtype=float)
    p_now = np.asarray(p_now, dtype=float)

    diff = p_nom - q_pred
    dist = np.linalg.norm(diff, axis=0)

    # Handle nominal plan being too close to other drone
    bad = dist < 1e-3  # Plan sits on the other drone at this step, linearization is undefined
    diff[:, bad] = p_now.reshape(3, 1) - q_pred[:, bad]  # Use the current position instead
    dist = np.linalg.norm(diff, axis=0)  # Recompute the distance after replacing the bad steps

    # Handle nominal plan being too close to other drone and current position also being too close
    bad = dist < 1e-3  # If current position is also too close, linearization is still undefined
    diff[:, bad] = np.array([1.0, 0.0, 0.0]).reshape(3, 1)  # North: bad guess better than no guess
    dist = np.linalg.norm(diff, axis=0)  # Final lengths, with every column patched to be nonzero

    n = diff / dist  # Normal vector pointing from the other drone to this drone
    # Right-hand rule: turn n toward our right, r = n x z_down = (n_y, -n_x, 0), so drones pass
    # on the same side instead of stalling head-on. n stays a unit vector, so the wall stays safe
    r = np.stack([n[1], -n[0], np.zeros_like(n[0])])
    r_len = np.linalg.norm(r, axis=0)
    turn = r_len > 1e-3  # Other drone straight above or below: no "right", leave n as is
    n[:, turn] = np.cos(rotation) * n[:, turn] + np.sin(rotation) * r[:, turn] / r_len[turn]
    # Uncertainty half-widths: GPS error, plus the most it can have moved off its predicted path
    # by accelerating since the message was sent (the tracker already moved it by age * velocity)
    drift = 0.5 * drone.age**2
    u_h = gps_error_scale * drone.err_h + drift * max_accel[0]
    u_v = gps_error_scale * drone.err_v + drift * max_accel[1]
    # Farthest the ellipsoid reaches along each wall's normal (its support function)
    margin = np.hypot(u_h * np.hypot(n[0], n[1]), u_v * n[2])

    # Wall per step: n_k . p_k >= c_k keeps p_k at least d_safe from anywhere in the ellipsoid
    c = np.sum(n * q_pred, axis=0) + d_safe + margin

    return n, c


class CBFMPCConfig(MPCConfig):
    # Typo like "hmin:" must fail at mission load, not fly with the default floor
    model_config = ConfigDict(extra="forbid")
    type: Literal["cbf_mpc"] = "cbf_mpc"
    # Tuned in SITL drone crossings: gentler accelerations so passing drones don't sway
    accel_weight: float = 2.0
    # Tuned in sim crossings and swaps: halves jerk while passing, same closest approach and time
    jerk_weight: float = 0.2
    max_vertical_accel: float = 3.0  # m/s^2

    # Floor CBF parameters in addition to the MPC parameters
    h_min: float = 0.5  # m, lowest allowed height above the takeoff point
    floor_alpha: float = 4.0  # 1/s, max descent speed = floor_alpha * margin
    # Cost per meter of slack, large rho -> floor rule only bends when no plan feasible
    rho: float = 1000.0

    # Drone CBF parameters in addition to the MPC parameters
    # m, guaranteed minimum planned distance, so real drones lagging their plans stay over 1 m.
    # With rotation_angle, drones typically pass at d_safe / cos(rotation_angle)
    d_safe: float = 1.5
    drone_alpha: float = 2.0  # 1/s, max closing speed = drone_alpha * margin
    max_drones: int = 3  # Maximum number of drones to consider in the CBF constraints
    # rad, turns each drone wall toward our right so drones pass on the same side instead of stalling
    rotation_angle: float = Field(0.5, ge=0.0, le=0.785)
    # Standard deviations of each drone's GPS error (eph/epv, ours and theirs) to keep clear of,
    # added to d_safe. 2 covers about 95%. With RTK fixed this adds only a few cm, and it grows
    # as the GPS gets worse. SITL reports eph about 0.15 m and epv about 0.17 m
    gps_error_scale: float = Field(default=2.0, ge=0.0)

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
    """MPCController plus a control barrier function for the ground and other drones.
    The plan may approach h_min only as fast as floor_alpha allows,
    and it also may approach other drones only as fast as drone_alpha allows."""

    def __init__(self, c: CBFMPCConfig) -> None:
        self._last_plan: np.ndarray | None = None  # (6, N+1) states from the last good solve
        self._drones: list[DronePrediction] = []
        # (horizontal, vertical) m/s^2 another drone may accelerate, as every drone flies this config
        self._max_accel = (9.81 * np.tan(np.deg2rad(c.max_tilt_deg)), c.max_vertical_accel)
        super().__init__(c)
        self._last_pos: np.ndarray | None = None  # Forget the warm-up's fake zero state
        self._last_plan = None  # Forget the warm-up's fake zero plan

    def _cost_and_constraints(self):
        import cvxpy as cp  # Only import cvxpy if this controller is actually used

        cost, constraints = super()._cost_and_constraints()

        # Add CBF Variables for ground
        self.s_g = cp.Variable(self.c.horizon, nonneg=True)  # Slack for the ground barrier
        h_g = -self.x[2, :] - self.c.h_min  # Margin above the floor, per planned step

        # Add CBF Constraints for ground: h_g[k+1] >= (1 - gamma_g) * h_g[k] - s_g[k]
        constraints += [h_g[1:] >= (1 - self.c.gamma_g) * h_g[:-1] - self.s_g]

        # Add CBF Costs for ground
        cost += self.c.rho * cp.sum(self.s_g)  # Penalize slack in the cost

        # Add CBF Parameters for other drones
        N = self.c.horizon
        self.n_d = [cp.Parameter((3, N + 1)) for _ in range(self.c.max_drones)]
        self.c_d = [cp.Parameter(N + 1) for _ in range(self.c.max_drones)]

        for j in range(self.c.max_drones):
            self.n_d[j].value = np.zeros((3, N + 1))
            self.c_d[j].value = np.full(N + 1, PARKED_C)

        # Add CBF Variables for other drones
        self.s_d = cp.Variable((self.c.max_drones, N), nonneg=True)  # Slack for the drone barriers

        for j in range(self.c.max_drones):
            h_d = cp.sum(cp.multiply(self.n_d[j], self.x[0:3, :]), axis=0) - self.c_d[j]

            # Add CBF Constraints for other drones: h_d[k+1] >= (1 - gamma_d) * h_d[k] - s_d[j, k]
            constraints += [h_d[1:] >= (1 - self.c.gamma_d) * h_d[:-1] - self.s_d[j, :]]

        # Add CBF Costs for other drones
        cost += self.c.rho * cp.sum(self.s_d)

        return cost, constraints

    def _solver(self) -> str:
        import cvxpy as cp  # Only import cvxpy if this controller is actually used

        return cp.CLARABEL

    def _solve(self, state: np.ndarray, ref: np.ndarray) -> bool:
        """Like MPCController._solve, but records the position and turns a SolverError into a failed solve."""
        import cvxpy as cp  # Only import cvxpy if this controller is actually used

        self._last_pos = state[:3].copy()

        # Nominal plan
        if self._last_plan is not None:
            # Shift one step
            p_nom = np.hstack([self._last_plan[0:3, 1:], self._last_plan[0:3, -1:]])
        else:
            # No plan yet: walls face where we are
            p_nom = np.tile(state[:3, None], (1, self.c.horizon + 1))
        p_nom[:, 0] = state[:3]  # Step 0 is where we are now

        # One wall per slot
        for j in range(self.c.max_drones):
            if j < len(self._drones):
                n_d, c_d = linearize_drone_cbf(
                    p_nom,
                    self._drones[j],
                    state[:3],
                    self.c.d_safe,
                    rotation=self.c.rotation_angle,
                    gps_error_scale=self.c.gps_error_scale,
                    max_accel=self._max_accel,
                )
            else:
                n_d, c_d = np.zeros((3, self.c.horizon + 1)), np.full(self.c.horizon + 1, PARKED_C)
            self.n_d[j].value, self.c_d[j].value = n_d, c_d

        try:
            solve_ok = super()._solve(state, ref)
            self._last_plan = self.x.value.copy() if solve_ok else None
            return solve_ok
        except cp.SolverError:
            self._last_plan = None
            return False

    def _fallback(self, state: np.ndarray, points: list[TrajectoryPoint]) -> TrajectoryPoint:
        """Hold the last good position (or the reference before any), never below the floor."""
        held = self._last_pos if self._last_pos is not None else points[0].position
        position = np.array(held, dtype=float)  # A copy, so the clamp can't edit the source
        position[2] = min(position[2], -self.c.h_min)  # NED: height >= h_min means z <= -h_min
        return TrajectoryPoint(position, np.zeros(3), np.zeros(3), points[0].yaw)

    def step(
        self,
        state: np.ndarray,
        trajectory: Trajectory,
        t: float,
        *,
        drones: Sequence[DronePrediction] = (),
    ) -> TrajectoryPoint:
        self._drones = list(drones)  # _solve reads them, it only gets state and ref
        return super().step(state, trajectory, t, drones=drones)
