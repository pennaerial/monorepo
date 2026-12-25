"""The path clock: a drone avoids others by slowing down along its path, not by leaving it."""

from __future__ import annotations

import math
from collections.abc import Sequence
from typing import Any

import numpy as np
from pydantic import BaseModel, ConfigDict, Field, field_validator

from iarc_flight.controllers.base import DronePrediction
from iarc_flight.trajectories.base import Trajectory
from iarc_flight.trajectories.retimed import Retimed

CLEARANCE_MARGIN = 0.8  # m, default buffer above the rotated backup CBF radius


def effective_cbf_radius(d_safe: float, rotation_angle: float) -> float:
    """Horizontal radius where a right-hand-rotated CBF wall activates: d_safe / cos(rot)."""
    return d_safe / math.cos(rotation_angle)


def default_clearance(d_safe: float, rotation_angle: float) -> float:
    """Default PathClock clearance: comfortably outside the rotated backup CBF radius."""
    return effective_cbf_radius(d_safe, rotation_angle) + CLEARANCE_MARGIN


class AvoidConfig(BaseModel):
    model_config = ConfigDict(extra="forbid")

    # m, horizontal distance between our reference and other drones' plans (on top of GPS/age margin).
    # None auto-computes d_safe / cos(rotation_angle) + 0.8 so slowing down handles normal crossings
    # without the backup CBF pulling the drone off its path.
    clearance: float | None = Field(default=None, gt=0)
    # Speeds to try, as fractions of the planned speed. The fastest clear one is used.
    rates: tuple[float, ...] = (1.0, 0.75, 0.5, 0.25, 0.0)
    max_drop: float = Field(default=0.25, gt=0)  # max rate decrease per controller update
    max_rise: float = Field(default=0.1, gt=0)  # max rate increase per controller update

    @field_validator("rates")
    @classmethod
    def _check_rates(cls, rates: tuple[float, ...]) -> tuple[float, ...]:
        if not rates or any(not (0.0 <= r <= 1.0) for r in rates):
            raise ValueError("rates must be non-empty with values in [0, 1]")
        return rates


def horizontal_uncertainty(
    drone: DronePrediction, gps_error_scale: float, max_h_accel: float
) -> float:
    """Horizontal uncertainty radius (m) from combined GPS error and acceleration since message."""
    return gps_error_scale * drone.err_h + 0.5 * drone.age**2 * max_h_accel


def backup_drones(
    route: np.ndarray,
    position: np.ndarray,
    drones: Sequence[DronePrediction],
    d_safe: float,
    rotation_angle: float = 0.0,
    gps_error_scale: float = 0.0,
    max_h_accel: float = 0.0,
) -> list[DronePrediction]:
    """Drones to pass to the backup CBF, sorted closest first.

    Always includes non-yielding drones (lower ID or not tracking). Higher-ID tracking drones are
    normally left out so the priority drone stays on its path, but are included as a last-resort
    safety net if their predicted path intrudes within (d_safe + uncertainty) / cos(rotation_angle)
    of either our planned route or our actual current position.
    """
    pos = np.asarray(position, dtype=float)
    cos_rot = math.cos(rotation_angle)
    active = []
    for d in drones:
        if not d.yields:
            active.append(d)
            continue
        u_h = horizontal_uncertainty(d, gps_error_scale, max_h_accel)
        threshold = (d_safe + u_h) / cos_rot
        route_dist = float(np.linalg.norm(route[:2] - d.q[:2], axis=0).min())
        pos_dist = float(np.linalg.norm(pos[:2, None] - d.q[:2], axis=0).min())
        if min(route_dist, pos_dist) < threshold:
            active.append(d)
    active.sort(key=lambda d: float(np.linalg.norm(d.q[:, 0] - pos)))
    return active


class PathClock:
    """Path time `tau` advances at `rate` (0 to 1) of real time, so the drone can fall behind
    its schedule without leaving its path. `dt` and `horizon` match the controller's steps."""

    @classmethod
    def for_mpc(cls, avoid: AvoidConfig, controller: Any) -> PathClock:
        """Build a PathClock matched to an MPCConfig's step size, tilt limit, and CBF radius."""
        clearance = (
            avoid.clearance
            if avoid.clearance is not None
            else default_clearance(controller.d_safe, controller.rotation_angle)
        )
        return cls(
            avoid,
            controller.dt,
            controller.horizon,
            clearance=clearance,
            d_safe=controller.d_safe,
            rotation_angle=controller.rotation_angle,
            gps_error_scale=controller.gps_error_scale,
            max_h_accel=controller.max_h_accel,
        )

    def __init__(
        self,
        c: AvoidConfig,
        dt: float,
        horizon: int,
        *,
        clearance: float,
        d_safe: float = 1.5,
        rotation_angle: float = 0.0,
        gps_error_scale: float = 0.0,
        max_h_accel: float = 0.0,
    ) -> None:
        self.c, self.dt, self.horizon = c, dt, horizon
        self.clearance = clearance
        self.d_safe = d_safe
        self.rotation_angle = rotation_angle
        self.gps_error_scale = gps_error_scale
        self.max_h_accel = max_h_accel
        self.tau = 0.0
        self.rate = 1.0
        self.route = np.zeros((3, horizon + 1))  # chosen reference, 3D local NED per step

    def advance(self, time_delta: float) -> None:
        self.tau += time_delta * self.rate

    def preview(self, target: float) -> tuple[np.ndarray, np.ndarray]:
        """Path time and rate at every step if the rate heads for `target` from now on. It can
        only change by max_drop / max_rise per step, so it takes a few steps to get there."""
        rates = np.empty(self.horizon + 1)
        rate = self.rate
        for k in range(self.horizon + 1):
            rate = float(np.clip(target, rate - self.c.max_drop, rate + self.c.max_rise))
            rates[k] = rate
        taus = self.tau + self.dt * np.concatenate([[0.0], np.cumsum(rates[:-1])])
        return taus, rates

    def choose(self, trajectory: Trajectory, drones: Sequence[DronePrediction]) -> Retimed:
        """Pick this update's rate and return the trajectory as it will be flown from now.

        Slows down for every non-yielding drone in `drones` (lower ID or not tracking). Takes the
        fastest rate whose reference keeps `clearance` (+ horizontal uncertainty) from all of them,
        or the one with the most room if none does.
        """
        obstacles = [d for d in drones if not d.yields]
        best = None
        for target in sorted(self.c.rates, reverse=True):
            taus, rates = self.preview(target)
            route = np.array([trajectory.sample(tau).position for tau in taus]).T
            gap = min(
                (
                    float(np.linalg.norm(route[:2] - d.q[:2], axis=0).min())
                    - horizontal_uncertainty(d, self.gps_error_scale, self.max_h_accel)
                    for d in obstacles
                ),
                default=np.inf,
            )
            if best is None or gap > best[0]:
                best = (gap, taus, rates, route)
            if gap >= self.clearance:
                break
        _, taus, rates, self.route = best
        self.rate = float(rates[0])
        return Retimed(trajectory, taus, rates, self.dt)

    def backup_drones(
        self, position: np.ndarray, drones: Sequence[DronePrediction]
    ) -> list[DronePrediction]:
        """Select drones for the backup MPC CBF using this clock's chosen route and CBF geometry."""
        return backup_drones(
            self.route,
            position,
            drones,
            self.d_safe,
            self.rotation_angle,
            self.gps_error_scale,
            self.max_h_accel,
        )


def distance_to_route(trajectory: Trajectory, tau: float, position: np.ndarray) -> float:
    """How far `position` is from the path itself, however far ahead or behind schedule the
    drone is. Checks the stretch of path within a second of path time `tau`."""
    points = np.array([trajectory.sample(t).position for t in tau + np.linspace(-1.0, 1.0, 21)])
    start, step = points[:-1], np.diff(points, axis=0)
    length2 = np.maximum(np.sum(step**2, axis=1), 1e-12)
    along = np.clip(np.sum((position - start) * step, axis=1) / length2, 0.0, 1.0)
    return float(np.linalg.norm(start + along[:, None] * step - position, axis=1).min())
