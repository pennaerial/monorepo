import multiprocessing as mp
import os
import signal
import threading
import time
from concurrent.futures import Future, ProcessPoolExecutor
from typing import Annotated, Literal, override

import numpy as np
from pydantic import Field, model_validator
from rclpy.node import Node
from uav.vehicles.UAV import UAV
from vehicle_common.mode import Mode
from vehicle_common.mode_loader import ParamsBase, register_mode

from iarc_flight.controllers.cbf_mpc import CBFMPCConfig
from iarc_flight.controllers.feedforward import FeedforwardConfig
from iarc_flight.controllers.mpc import MPCConfig
from iarc_flight.runtime.drones import DroneShare
from iarc_flight.runtime.gps import RtkMonitor
from iarc_flight.runtime.stop import StopPlanner, StopTrigger
from iarc_flight.trajectories.base import Trajectory
from iarc_flight.trajectories.circle import CircleConfig
from iarc_flight.trajectories.min_snap import MinSnapConfig
from iarc_flight.trajectories.time_scaled import TimeScaled

ControllerConfig = Annotated[
    FeedforwardConfig | MPCConfig | CBFMPCConfig, Field(discriminator="type")
]
TrajectoryConfig = Annotated[CircleConfig | MinSnapConfig, Field(discriminator="type")]


_planner: ProcessPoolExecutor | None = None  # shared by every trackmode in the mission
SCALE_RATE = 1.0  # per s, fastest the path's speed fraction may change when time scaling


def planner() -> ProcessPoolExecutor:
    """One worker process that builds trajectories, started (and its imports loaded) on first use."""
    global _planner
    if _planner is None:
        _planner = ProcessPoolExecutor(
            max_workers=1, mp_context=mp.get_context("spawn"), initializer=_planner_init
        )
        _planner.submit(int)  # start the worker now, so its ~1 s of imports happens at mission load
    return _planner


def _planner_init() -> None:
    signal.signal(signal.SIGINT, signal.SIG_IGN)  # Ignore Ctrl-C in the worker,
    # The node's pid as the node recorded it: os.getppid() here could already be init's if the
    # node died while this worker was still starting up
    parent = mp.parent_process()
    parent = parent.pid if parent is not None else os.getppid()

    def exit_with_parent() -> None:
        while os.getppid() == parent:
            time.sleep(1.0)
        os._exit(0)

    threading.Thread(target=exit_with_parent, daemon=True).start()
    import iarc_flight.trajectories.min_snap_time  # noqa: F401  preload scipy.optimize


def timed_build(
    config: "TrajectoryConfig", start: np.ndarray, yaw: float
) -> tuple[Trajectory, float]:
    """Builds the trajectory (in the planner process) and returns it with the build's wall time."""
    t0 = time.perf_counter()
    traj = config.build(start, yaw)
    return traj, time.perf_counter() - t0


class TrackParams(ParamsBase):
    trajectory: TrajectoryConfig
    controller: ControllerConfig = FeedforwardConfig()
    # What brakes it at once and returns `stop` (map it to an iarc_flight.StopMode)
    stop_on: list[Literal["service", "rtk_loss", "drone_loss"]] = []
    gps_topic: str | None = None  # None = PX4's vehicle_gps_position
    gps_timeout: float = Field(default=1.0, gt=0)  # s
    # Other drones to avoid, e.g. [uav_0, uav_1, uav_2]; our own name is skipped
    avoid: list[str] = []
    # m, drone_loss only for drones last seen above this (one on the ground can't hit us)
    lost_min_height: float = Field(default=0.3, ge=0)
    # s, max hold at the start for every drone in avoid to be heard, then drone_loss
    avoid_wait: float = Field(default=5.0, gt=0)
    # Slow the path while we are behind it (e.g. dodging a drone) instead of sprinting to catch up
    time_scaling: bool = False
    # m behind the path along it: full speed up to slow_lag, slowest from slowest_lag on
    slow_lag: float = Field(default=0.1, ge=0)
    slowest_lag: float = Field(default=0.5, gt=0)
    # Slowest the path runs, as a fraction of its planned speed
    min_time_scale: float = Field(default=0.2, gt=0, le=1)

    @model_validator(mode="after")
    def _avoid_needs_drone_loss(self) -> "TrackParams":
        if self.avoid and "drone_loss" not in self.stop_on:
            raise ValueError(
                "avoid needs drone_loss in stop_on, to stop when other drones can't be seen"
            )
        if self.avoid and not isinstance(self.controller, CBFMPCConfig):
            raise ValueError("avoid needs controller type cbf_mpc, the only one that avoids drones")
        return self

    @model_validator(mode="after")
    def _check_time_scaling(self) -> "TrackParams":
        if self.slowest_lag <= self.slow_lag:
            raise ValueError("slowest_lag must be greater than slow_lag")
        return self


@register_mode(
    id="iarc_flight.TrackMode",
    params_cls=TrackParams,
    targets=[UAV],
    transition_labels=["complete", "stop"],
)
class TrackMode(Mode[UAV, TrackParams]):
    """Flies a trajectory with a controller, both picked by `type` in the mission."""

    @override
    def initialize(self, node: Node, vehicle: UAV, params: TrackParams) -> None:
        self.node = node
        self.vehicle = vehicle
        self.params = params
        # Built at startup so the MPC's slow first solve isn't mid-flight
        self.controller = params.controller.build()
        self.trajectory = None  # placed at the drone on the first update
        # Planning can take a while (time_optimal min snap runs SLSQP), so it runs in another
        # process while the drone holds where tracking started
        planner()
        self.planning: tuple[Future, np.ndarray, float] | None = None  # (build, hold pos, yaw)
        self.plan_start = 0.0  # perf_counter when planning began
        self.plan_time = 0.0  # s spent building the trajectory
        self.t = 0.0
        self.s = 1.0  # rate the path's clock runs at, 1 = planned speed
        self.errors: list[float] = []
        self.step_ms: list[float] = []
        self.speeds: list[float] = []
        self.scales: list[float] = []
        self.trigger = StopTrigger.get(node) if params.stop_on else None
        if "rtk_loss" in params.stop_on:
            self.rtk = RtkMonitor.get(node, vehicle, params.gps_topic, params.gps_timeout)
        # Always share our state so others can avoid us, even if we avoid nobody
        self.share = DroneShare.get(node, vehicle)
        self.share.follow(params.avoid)

    @override
    def on_enter(self) -> None:
        self.stop_planner = None
        if self.trigger is not None:
            self.stop_planner = StopPlanner.existing(self.node)  # configured by the StopMode
            self.trigger.arm(self.params.stop_on)
            if "rtk_loss" in self.params.stop_on:
                self.rtk.watch(True)  # not RTK fixed on entry stops right away

    @property
    def stopping(self) -> bool:
        return self.trigger is not None and self.trigger.fired is not None

    @override
    def on_update(self, time_delta: float) -> None:
        pos = self.vehicle.local_position
        if pos is None:
            self.node.get_logger().warning(
                "TrackMode not updating: no valid position", throttle_duration_sec=1.0
            )
            return
        # Local NED position and velocity
        state = np.array([pos.x, pos.y, pos.z, pos.vx, pos.vy, pos.vz])

        # Stopping: brake until the `stop` transition, never track again
        if self.stopping:
            self.stop_planner.publish(self.stop_planner.step(state))
            return

        # First update plans the trajectory from the drone, holding until it is ready; later
        # updates advance time along it
        if self.trajectory is None:
            if self.planning is None:
                yaw = self.vehicle.yaw if self.vehicle.yaw is not None else pos.heading
                hold = state[:3].copy()
                self.plan_start = time.perf_counter()
                build = planner().submit(timed_build, self.params.trajectory, hold, yaw)
                self.planning = (build, hold, yaw)
            build, hold, hold_yaw = self.planning
            if not build.done() or self.waiting_for_drones():
                self.vehicle.publish_trajectory_setpoint(hold, np.zeros(3), np.zeros(3), hold_yaw)
                self.step_stop(state)
                return
            self.trajectory, self.plan_time = build.result()  # re-raises a planning error
            self.log_plan()
        else:
            self.s = self.time_scale(state, time_delta)
            self.t += self.s * time_delta

        # Ask the controller for a setpoint, timing it and recording distance from the ideal path
        drones = self.other_drones()
        if self.stopping:  # drone_loss just fired -> brake now, not on the next update
            self.stop_planner.publish(self.stop_planner.step(state))
            return
        start = time.perf_counter()
        path = self.trajectory
        if self.params.time_scaling:  # the MPC's whole horizon runs at the slowed rate
            path = TimeScaled(self.trajectory, self.t, self.s)
        setpoint = self.controller.step(state, path, self.t, drones=drones)
        self.step_ms.append((time.perf_counter() - start) * 1000.0)
        planned = self.trajectory.sample(self.t).position
        self.errors.append(np.linalg.norm(state[:3] - planned))
        self.speeds.append(float(np.linalg.norm(state[3:])))
        self.scales.append(self.s)

        self.vehicle.publish_trajectory_setpoint(
            setpoint.position, setpoint.velocity, setpoint.acceleration, setpoint.yaw
        )
        self.step_stop(state)

    def step_stop(self, state: np.ndarray) -> None:
        """Keep a stop setpoint from this state ready for a trigger to send immediately."""
        if self.stop_planner is not None:
            self.stop_planner.step(state)

    def time_scale(self, state: np.ndarray, time_delta: float) -> float:
        """Rate for the path's clock: below 1 while we are behind the path, changing smoothly."""
        p = self.params
        if not p.time_scaling:
            return 1.0
        ref = self.trajectory.sample(self.t)
        speed = np.linalg.norm(ref.velocity)
        # How far the path is ahead of us along its direction of travel (0 while it is stopped)
        lag = (ref.position - state[:3]) @ ref.velocity / speed if speed > 0.1 else 0.0
        frac = np.clip((lag - p.slow_lag) / (p.slowest_lag - p.slow_lag), 0.0, 1.0)
        target = 1.0 - frac * (1.0 - p.min_time_scale)
        step = SCALE_RATE * time_delta
        return float(np.clip(target, self.s - step, self.s + step))

    def other_drones(self) -> list[np.ndarray]:
        """Other drones' predicted paths for the controller. Fires drone_loss if they can't be placed."""
        c = self.params.controller
        if not self.params.avoid or not isinstance(c, CBFMPCConfig):
            return []
        drones = self.share.predictions(c.dt, c.horizon, c.max_drones)
        if drones is None:
            self.trigger.fire("drone_loss", "no GPS origin, can't place other drones")
            return []
        lost = [
            name
            for name in self.share.lost(self.params.lost_min_height)
            if name in self.params.avoid
        ]
        if lost:
            self.trigger.fire("drone_loss", f"{', '.join(lost)} went silent while flying")
            return []
        return drones

    def waiting_for_drones(self) -> bool:
        """True while a drone in avoid has never been heard; fires drone_loss after avoid_wait s."""
        unheard = self.share.unheard(self.params.avoid)
        if not unheard:
            return False
        if time.perf_counter() - self.plan_start > self.params.avoid_wait:
            self.trigger.fire("drone_loss", f"{', '.join(unheard)} never heard")
        return True

    def log_plan(self) -> None:
        held = time.perf_counter() - self.plan_start
        self.log(
            f"Tracking {self.params.trajectory.type} with {self.params.controller.type}, "
            f"path generated in {self.plan_time * 1000:.0f} ms (held {held * 1000:.0f} ms)"
        )
        alloc = getattr(self.trajectory, "time_allocation", None)
        if alloc is not None:
            self.log(
                f"Time optimal: {alloc.status} in {alloc.solve_time * 1000:.0f} ms, "
                f"stretch {alloc.stretch:.3f}, "
                f"T = [{', '.join(f'{T:.2f}' for T in alloc.durations)}]"
            )
        if hasattr(self.trajectory, "max_speed"):
            self.log(
                f"Planned {self.trajectory.total_time:.1f} s, max speed {self.trajectory.max_speed:.2f} m/s, "
                f"max accel {self.trajectory.max_accel:.2f} m/s^2"
            )

    @override
    def on_exit(self) -> None:
        if self.trigger is not None:
            self.trigger.disarm()
        if "rtk_loss" in self.params.stop_on:
            self.rtk.watch(False)
        if self.errors:
            e = np.array(self.errors)
            self.log(
                f"Tracking error rms {np.sqrt(np.mean(e**2)):.2f} m, max {e.max():.2f} m, "
                f"controller step max {max(self.step_ms):.1f} ms, flown max speed {max(self.speeds):.2f} m/s"
            )
            if self.params.time_scaling:
                self.log(
                    f"Time scaling: path ran at {min(self.scales):.2f} of planned speed at slowest"
                )

    @override
    def check_status(self) -> str:
        if self.stopping:
            return "stop"
        done = self.trajectory is not None and self.trajectory.done(self.t)
        return "complete" if done else "continue"
