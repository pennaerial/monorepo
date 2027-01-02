from __future__ import annotations

import math
from collections.abc import Sequence
from typing import Literal

import numpy as np
from pydantic import Field, model_validator

from iarc_flight.controllers.base import Controller, ControllerConfigBase, DronePrediction
from iarc_flight.trajectories.base import Trajectory, TrajectoryPoint

# Wall offset for an unused drone slot (1 km away -> never binds)
PARKED_C = -1000.0


def linearize_drone_cbf(
    p_nom,
    drone: DronePrediction,
    p_now,
    d_safe: float,
    rotation: float = 0.0,
    gps_error_scale: float = 0.0,
    max_accel: tuple[float, float] = (0.0, 0.0),
) -> tuple[np.ndarray, np.ndarray]:
    """Linearize the drone CBF constraint into tangent-plane walls, one per plan step.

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
    farthest that ellipsoid reaches along n, so any p behind the wall stays at least d_safe from
    every point in the ellipsoid, whatever the rotation.
    """
    p_nom = np.asarray(p_nom, dtype=float)
    q_pred = np.asarray(drone.q, dtype=float)
    p_now = np.asarray(p_now, dtype=float)

    diff = p_nom - q_pred
    dist = np.linalg.norm(diff, axis=0)

    # Nominal plan sits on the other drone at this step -> face our current position instead
    bad = dist < 1e-3
    diff[:, bad] = p_now.reshape(3, 1) - q_pred[:, bad]
    dist = np.linalg.norm(diff, axis=0)

    # Current position is also on top of the other drone -> fall back to a finite unit direction
    bad = dist < 1e-3
    diff[:, bad] = np.array([1.0, 0.0, 0.0]).reshape(3, 1)
    dist = np.linalg.norm(diff, axis=0)

    n = diff / dist  # Unit normal pointing from the other drone toward this drone
    # Right-hand rule: turn n toward our right, r = n x z_down = (n_y, -n_x, 0), so drones pass
    # on the same side instead of stalling head-on. n stays a unit vector, so the wall stays safe.
    r = np.stack([n[1], -n[0], np.zeros_like(n[0])])
    r_len = np.linalg.norm(r, axis=0)
    turn = r_len > 1e-3  # Other drone straight above or below: no horizontal "right"
    n[:, turn] = np.cos(rotation) * n[:, turn] + np.sin(rotation) * r[:, turn] / r_len[turn]

    # Uncertainty half-widths: GPS error plus max acceleration drift since the message arrived
    drift = 0.5 * drone.age**2
    u_h = gps_error_scale * drone.err_h + drift * max_accel[0]
    u_v = gps_error_scale * drone.err_v + drift * max_accel[1]
    # Support function of the ellipsoid along each wall normal
    margin = np.hypot(u_h * np.hypot(n[0], n[1]), u_v * n[2])

    c = np.sum(n * q_pred, axis=0) + d_safe + margin
    return n, c


class MPCConfig(ControllerConfigBase):
    type: Literal["mpc"] = "mpc"
    dt: float = Field(default=0.1, gt=0)  # s, matches the 10 Hz mode update
    horizon: int = Field(default=20, ge=1)  # steps, so 2 s ahead
    max_tilt_deg: float = Field(default=30.0, gt=0, lt=90)  # sets the horizontal accel limit
    max_vertical_accel: float = Field(default=3.0, gt=0)  # m/s^2
    max_speed: float = Field(default=3.0, gt=0)  # m/s per axis
    position_weight: float = Field(default=10.0, ge=0)
    # Per axis (x, y, z), overrides position_weight
    position_weights: tuple[float, float, float] | None = None
    velocity_weight: float = Field(default=1.0, ge=0)
    accel_weight: float = Field(default=2.0, ge=0)
    # Cost of changing acceleration between steps ((m/s^3)^2), smooths sudden swerves
    jerk_weight: float = Field(default=0.2, ge=0.0)

    # Floor CBF: set h_min to None to disable
    h_min: float | None = 0.5  # m, lowest allowed height above the takeoff point
    floor_alpha: float = 4.0  # 1/s, max descent speed = floor_alpha * margin

    # Drone CBF: set max_drones to 0 to disable
    d_safe: float = Field(default=1.5, gt=0)  # m, guaranteed minimum planned distance
    drone_alpha: float = 2.0  # 1/s, max closing speed = drone_alpha * margin
    max_drones: int = Field(default=3, ge=0)  # Maximum number of other drones in the CBF
    # rad, turns each drone wall toward our right so drones pass on the same side
    rotation_angle: float = Field(default=0.5, ge=0.0, le=0.785)
    # Standard deviations of combined GPS error (eph/epv) added to d_safe
    gps_error_scale: float = Field(default=2.0, ge=0.0)

    # Cost per metre of barrier slack; large rho bends a barrier only when no plan is feasible
    rho: float = Field(default=1000.0, gt=0)

    @property
    def max_h_accel(self) -> float:
        """Horizontal acceleration limit (m/s^2) derived from max_tilt_deg."""
        return 9.81 * math.tan(math.radians(self.max_tilt_deg))

    @property
    def gamma_g(self) -> float:
        """Per-step floor barrier decay rate."""
        return self.floor_alpha * self.dt

    @property
    def gamma_d(self) -> float:
        """Per-step drone barrier decay rate."""
        return self.drone_alpha * self.dt

    @property
    def supports_avoidance(self) -> bool:
        return self.max_drones > 0

    @model_validator(mode="after")
    def _check_gammas(self) -> MPCConfig:
        if not 0.0 < self.gamma_g <= 1.0:
            raise ValueError(f"floor_alpha * dt = {self.gamma_g:.3f} must be in (0, 1]")
        if not 0.0 < self.gamma_d <= 1.0:
            raise ValueError(f"drone_alpha * dt = {self.gamma_d:.3f} must be in (0, 1]")
        return self

    def build(self) -> MPCController:
        return MPCController(self)


class MPCController(Controller):
    """Double-integrator linear MPC with optional floor and drone control barrier functions.

    Plans `horizon` steps along the trajectory within tilt/accel/speed limits and sends PX4 the
    first step. Floor (`h_min`) and drone (`max_drones`) barriers are enabled by default and can
    each be disabled via config (`h_min=None`, `max_drones=0`).
    """

    def __init__(self, c: MPCConfig) -> None:
        import cvxpy as cp  # Only needed when a mission uses MPC

        self.c = c
        n, dt = c.horizon, c.dt
        a_xy_max = c.max_h_accel
        self._max_accel = (a_xy_max, c.max_vertical_accel)

        self.x0 = cp.Parameter(6)
        self.ref = cp.Parameter((6, n + 1))
        self.u_prev = cp.Parameter(3, value=np.zeros(3))
        self.x = cp.Variable((6, n + 1))
        self.u = cp.Variable((3, n))

        eye, zero = np.eye(3), np.zeros((3, 3))
        A = np.block([[eye, dt * eye], [zero, eye]])
        B = np.vstack([0.5 * dt**2 * eye, dt * eye])

        position = c.position_weights or (c.position_weight,) * 3
        w = np.sqrt([*position] + [c.velocity_weight] * 3).reshape(6, 1)
        cost = cp.sum_squares(cp.multiply(w, self.x - self.ref)) + c.accel_weight * cp.sum_squares(
            self.u
        )
        if c.jerk_weight > 0:
            jerk = cp.sum_squares(self.u[:, 0] - self.u_prev)
            if n > 1:
                jerk += cp.sum_squares(cp.diff(self.u, axis=1))
            cost += c.jerk_weight / dt**2 * jerk

        constraints = [self.x[:, 0] == self.x0]
        for k in range(n):
            constraints += [
                self.x[:, k + 1] == A @ self.x[:, k] + B @ self.u[:, k],
                cp.abs(self.u[:2, k]) <= a_xy_max,
                cp.abs(self.u[2, k]) <= c.max_vertical_accel,
                cp.abs(self.x[3:, k + 1]) <= c.max_speed,
            ]

        # Optional floor barrier: h_g = -z - h_min >= 0 (NED z is negative above takeoff)
        self.s_g = None
        if c.h_min is not None:
            self.s_g = cp.Variable(n, nonneg=True)
            h_g = -self.x[2, :] - c.h_min
            constraints += [h_g[1:] >= (1 - c.gamma_g) * h_g[:-1] - self.s_g]
            cost += c.rho * cp.sum(self.s_g)

        # Optional drone barriers: linear tangent-plane walls updated per step
        self.n_d: list[cp.Parameter] = []
        self.c_d: list[cp.Parameter] = []
        self.s_d = None
        if c.max_drones > 0:
            self.n_d = [
                cp.Parameter((3, n + 1), value=np.zeros((3, n + 1))) for _ in range(c.max_drones)
            ]
            self.c_d = [
                cp.Parameter(n + 1, value=np.full(n + 1, PARKED_C)) for _ in range(c.max_drones)
            ]
            self.s_d = cp.Variable((c.max_drones, n), nonneg=True)
            for j in range(c.max_drones):
                h_d = cp.sum(cp.multiply(self.n_d[j], self.x[0:3, :]), axis=0) - self.c_d[j]
                constraints += [h_d[1:] >= (1 - c.gamma_d) * h_d[:-1] - self.s_d[j, :]]
            cost += c.rho * cp.sum(self.s_d)

        self.problem = cp.Problem(cp.Minimize(cost), constraints)
        self.solver = cp.CLARABEL

        # Runtime state — cleared after the one-time DPP warmup so the fake zero solve leaves no trace
        self.reset()

        # Compile the DPP problem once at startup instead of on the first in-flight tick
        if not self._solve(np.zeros(6), np.zeros((6, n + 1)), ()):
            raise RuntimeError(f"MPC warmup solve failed (status: {self.problem.status})")
        self.reset()

    def _clear_plan(self) -> None:
        self.u_prev.value = np.zeros(3)
        self.plan = None
        self.slack_used = 0.0

    def reset(self) -> None:
        self._last_pos: np.ndarray | None = None
        self.failed = False
        self._clear_plan()

    def _update_drone_walls(self, state: np.ndarray, drones: Sequence[DronePrediction]) -> None:
        if self.c.max_drones == 0:
            return
        if self.plan is not None:
            # Shift last solved plan forward by one step as the linearization point
            p_nom = np.hstack([self.plan[:, 1:], self.plan[:, -1:]])
        else:
            p_nom = np.tile(state[:3, None], (1, self.c.horizon + 1))
        p_nom[:, 0] = state[:3]

        for j in range(self.c.max_drones):
            if j < len(drones):
                n_d, c_d = linearize_drone_cbf(
                    p_nom,
                    drones[j],
                    state[:3],
                    self.c.d_safe,
                    rotation=self.c.rotation_angle,
                    gps_error_scale=self.c.gps_error_scale,
                    max_accel=self._max_accel,
                )
            else:
                n_d = np.zeros((3, self.c.horizon + 1))
                c_d = np.full(self.c.horizon + 1, PARKED_C)
            self.n_d[j].value, self.c_d[j].value = n_d, c_d

    def _solve(
        self,
        state: np.ndarray,
        ref: np.ndarray,
        drones: Sequence[DronePrediction] = (),
    ) -> bool:
        import cvxpy as cp

        self._update_drone_walls(state, drones)
        self.x0.value, self.ref.value = state, ref
        try:
            self.problem.solve(solver=self.solver, warm_start=True)
        except cp.SolverError:
            self.failed = True
            self._clear_plan()
            return False

        solve_ok = self.problem.status in ("optimal", "optimal_inaccurate")
        if solve_ok:
            self.failed = False
            self.u_prev.value = self.u.value[:, 0].copy()
            self.plan = self.x.value[:3].copy()
            slacks = [
                float(np.max(var.value))
                for var in (self.s_g, self.s_d)
                if var is not None and var.value is not None
            ]
            self.slack_used = max(slacks, default=0.0)
        else:
            self.failed = True
            self._clear_plan()
        return solve_ok

    def _fallback(self, points: list[TrajectoryPoint]) -> TrajectoryPoint:
        """Hold the last good position (or the reference before any), never below h_min."""
        held = self._last_pos if self._last_pos is not None else points[0].position
        position = np.array(held, dtype=float)
        if self.c.h_min is not None:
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
        points = [trajectory.sample(t + k * self.c.dt) for k in range(self.c.horizon + 1)]
        ref = np.array([np.concatenate([p.position, p.velocity]) for p in points]).T
        if not np.all(np.isfinite(state)):
            self.failed = True
            self._clear_plan()
            return self._fallback(points)
        self._last_pos = state[:3].copy()
        if not self._solve(state, ref, drones):
            return self._fallback(points)
        x1 = self.x.value[:, 1]
        return TrajectoryPoint(x1[:3], x1[3:], self.u.value[:, 0], points[0].yaw)
