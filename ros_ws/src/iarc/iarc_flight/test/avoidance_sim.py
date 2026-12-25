"""Multi-drone closed-loop simulation for avoidance tests, with no ROS or PX4.

Every drone runs the real PathClock, DroneTracker (with relative 3D plans and lowest-ID priority),
and unified MPCController at 10 Hz, just as TrackMode does. Each drone is a double integrator
whose acceleration lags the MPC command by 80 ms, stepped at 1 kHz. Each has its own local NED
origin at its spawn point, and DroneState messages reach the other drones one update late.
"""

from __future__ import annotations

import math
import time
from dataclasses import dataclass, field
from itertools import combinations
from types import SimpleNamespace

import numpy as np
from iarc_flight.controllers.mpc import MPCConfig
from iarc_flight.runtime.drone_tracker import DroneTracker, from_local
from iarc_flight.runtime.path_clock import AvoidConfig, PathClock
from pydantic import BaseModel

TICK = 0.1  # s between controller updates
SUBSTEPS = 100  # physics steps per update
LAG = 0.08  # s, acceleration response lag
HOME = (39.95, -75.19, 10.0)  # (lat, lon, alt) of world origin
ALTITUDE = 3.0  # m


def spawn_origin(spawn: np.ndarray) -> tuple[float, float, float]:
    """(lat, lon, alt) of a local NED frame whose origin is `spawn` (north, east) from HOME."""
    return from_local(np.array([spawn[0], spawn[1], 0.0]), HOME)


@dataclass
class Drone:
    id: int
    spawn: np.ndarray  # (north, east) of its local origin in the world
    trajectory_config: BaseModel
    avoid: bool
    controller_config: MPCConfig
    avoid_config: AvoidConfig = field(default_factory=AvoidConfig)
    start_delay: float = 0.0  # s it hovers (tracking=False) before starting its trajectory
    rogue: bool = False  # ignores others while claiming tracking=True (tests last-resort CBF)
    state: np.ndarray = field(init=False)  # local NED position and velocity
    accel: np.ndarray = field(init=False)

    def __post_init__(self) -> None:
        self.name = f"uav_{self.id}"
        self.state = np.array([0.0, 0.0, -ALTITUDE, 0.0, 0.0, 0.0])
        self.accel = np.zeros(3)
        self.origin = spawn_origin(self.spawn)
        self.trajectory = self.trajectory_config.build(self.state[:3].copy(), 0.0)
        self.controller = self.controller_config.build()
        self.clock = PathClock.for_mpc(self.avoid_config, self.controller_config)
        self.tracker = DroneTracker(timeout=0.5, gap_warn=0.15, own_name=self.name)
        self.outbox: SimpleNamespace | None = None
        self.command = np.zeros(3)

    def world(self) -> np.ndarray:
        return self.state[:2] + self.spawn

    def _make_state(
        self, tracking: bool, offsets: np.ndarray | None, plan_dt: float
    ) -> SimpleNamespace:
        lat, lon, alt = from_local(self.state[:3], self.origin)
        return SimpleNamespace(
            vehicle_name=self.name,
            armed=True,
            tracking=tracking,
            lat=lat,
            lon=lon,
            alt=alt,
            eph=0.0,
            epv=0.0,
            velocity_ned=self.state[3:].tolist(),
            plan_dt=plan_dt if offsets is not None else 0.0,
            plan_north=offsets[0].tolist() if offsets is not None else [],
            plan_east=offsets[1].tolist() if offsets is not None else [],
            plan_down=offsets[2].tolist() if offsets is not None else [],
        )

    def update(self, now: float) -> dict:
        """One 10 Hz controller update. Returns telemetry for this tick."""
        c = self.controller_config
        if now < self.start_delay:  # hovering before trajectory: tracking=False, no shared plan
            self.outbox = self._make_state(False, None, 0.0)
            self.command = np.zeros(3)
            return {"rate": 1.0, "slack": 0.0, "solve_ms": 0.0, "fell_back": False}

        if now > self.start_delay:
            self.clock.advance(TICK)

        reference, step_t, cbf_drones = self.trajectory, self.clock.tau, []
        if self.avoid and not self.rogue:
            drones = self.tracker.predictions(
                now, self.origin, self.state[:3], c.dt, c.horizon, None, (0.0, 0.0)
            )
            reference = self.clock.choose(self.trajectory, drones)
            step_t = 0.0
            cbf_drones = self.clock.backup_drones(self.state[:3], drones)

        start = time.perf_counter()
        setpoint = self.controller.step(self.state, reference, step_t, drones=cbf_drones)
        solve_ms = (time.perf_counter() - start) * 1000.0
        self.command = np.asarray(setpoint.acceleration, dtype=float)

        plan = self.controller.plan
        if plan is not None:
            offsets = plan - plan[:, 0:1]
            self.outbox = self._make_state(self.avoid, offsets, c.dt)
        else:
            self.outbox = self._make_state(False, None, 0.0)
        return {
            "rate": self.clock.rate,
            "slack": self.controller.slack_used,
            "solve_ms": solve_ms,
            "fell_back": self.controller.plan is None,
        }

    def fly(self) -> None:
        """One 1 kHz physics substep."""
        h = TICK / SUBSTEPS
        self.accel += (self.command - self.accel) * h / LAG
        self.state[:3] += self.state[3:] * h + 0.5 * self.accel * h**2
        self.state[3:] += self.accel * h

    def sample_route(self, duration: float) -> None:
        end = getattr(self.trajectory, "total_time", None) or duration
        times = np.linspace(0.0, end, 4000)
        self.route = np.array([self.trajectory.sample(t).position for t in times])

    def route_error(self) -> float:
        return float(np.linalg.norm(self.route - self.state[:3], axis=1).min())


@dataclass
class Result:
    closest_pair: float  # m, horizontal, checked at 1 kHz
    route_error: float  # m, worst over every drone
    slack: float  # m, worst over every solve
    min_rate: dict[int, float]
    solve_ms: np.ndarray
    fallbacks: int
    finished: dict[int, bool]


def run(drones: list[Drone], duration: float) -> Result:
    """Fly `drones` together for `duration` seconds and summarize how the avoidance went."""
    for d in drones:
        d.sample_route(duration)

    closest = math.inf
    worst_route = 0.0
    worst_slack = 0.0
    min_rate = {d.id: 1.0 for d in drones}
    solve_ms: list[float] = []
    fallbacks = 0

    for tick in range(int(round(duration / TICK))):
        now = tick * TICK
        # Deliver the previous tick's broadcasts (100 ms latency) before this tick runs
        for sender in drones:
            if sender.outbox is None:
                continue
            for receiver in drones:
                if receiver.id != sender.id:
                    receiver.tracker.update(sender.outbox, now)

        for d in drones:
            info = d.update(now)
            min_rate[d.id] = min(min_rate[d.id], info["rate"])
            worst_slack = max(worst_slack, info["slack"])
            solve_ms.append(info["solve_ms"])
            fallbacks += int(info["fell_back"])

        for _ in range(SUBSTEPS):
            for d in drones:
                d.fly()
                worst_route = max(worst_route, d.route_error())
            for a, b in combinations(drones, 2):
                closest = min(closest, float(np.linalg.norm(a.world() - b.world())))

    finished = {d.id: d.trajectory.done(d.clock.tau) for d in drones}
    return Result(
        closest_pair=closest,
        route_error=worst_route,
        slack=worst_slack,
        min_rate=min_rate,
        solve_ms=np.array(solve_ms),
        fallbacks=fallbacks,
        finished=finished,
    )
