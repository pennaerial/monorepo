"""Single-drone IARC supervisor: survey policy -> minimum snap -> controller."""

from pathlib import Path
from typing import Literal

import numpy as np
from pydantic import Field, PositiveFloat
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from uav.vehicles.UAV import UAV
from vehicle_common.mode import Mode
from vehicle_common.mode_loader import ParamsBase, register_mode

from iarc_flight.controllers.feedforward import FeedforwardConfig
from iarc_flight.detection import SimMineDetector
from iarc_flight.minemap import MineMap
from iarc_flight.perception import Perception, PerceptionConfig
from iarc_flight.planning import SearchPlanner
from iarc_flight.runtime.gps import RtkMonitor
from iarc_flight.runtime.stop import StopPlanner, StopTrigger
from iarc_flight.tracking import ControllerConfig, TrackParams, TrajectoryFollower
from iarc_flight.trajectories.min_snap import Keyframe, MinSnapConfig


class SearchParams(ParamsBase, PerceptionConfig):
    """Flight and mapping settings plus the shared camera-processing configuration."""

    altitude: PositiveFloat = 4.0
    scan_speed: PositiveFloat = 3.0
    scan_acceleration: PositiveFloat = 1.0
    controller: ControllerConfig = FeedforwardConfig()
    stop_on: list[Literal["service", "rtk_loss"]] = Field(default_factory=list)
    gps_topic: str | None = None
    gps_timeout: PositiveFloat = 1.0
    world_origin_enu: tuple[float, float, float] = (0.0, 0.0, 0.0)
    camera_offset_frd: tuple[float, float, float] = (0.0, 0.0, -0.1)
    ground_z: float = 0.0
    association_radius: PositiveFloat = 0.1
    output_path: str = ""  # Default: /tmp/iarc/<vehicle.name>/mine_map.json.
    position_tolerance: PositiveFloat = 0.3
    speed_tolerance: PositiveFloat = 0.2
    settle_timeout: PositiveFloat = 10.0
    planning_timeout: PositiveFloat = 30.0


@register_mode(
    id="iarc_flight.SearchMode",
    params_cls=SearchParams,
    targets=[UAV],
    transition_labels=["complete", "failed", "stop"],
)
class SearchMode(Mode[UAV, SearchParams]):
    """Single-drone survey with prototype image detection and mine-map export."""

    transition_labels = ("complete", "failed", "stop")

    def initialize(self, node, vehicle: UAV, params: SearchParams) -> None:
        """Prepare the trajectory follower and RTK/stop helpers at mission load."""
        self.node, self.vehicle, self.params = node, vehicle, params
        self.detector = SimMineDetector()  # Load OpenCV before flight, not during mode entry.
        self.follower = TrajectoryFollower()
        # A valid initial config; no trajectory is executed until a leg is selected.
        initial = MinSnapConfig(keyframes=[Keyframe(x=0, y=0, z=-params.altitude, yaw=0, T=1)])
        self.follower.initialize(
            node, vehicle, TrackParams(trajectory=initial, controller=params.controller)
        )
        self.trigger = StopTrigger.get(node) if params.stop_on else None
        self.stop_planner = None
        self.rtk = (
            RtkMonitor.get(node, vehicle, params.gps_topic, params.gps_timeout)
            if "rtk_loss" in params.stop_on
            else None
        )
        self._running = False
        self._status = "continue"
        # The common manager does not deactivate modes during process shutdown.
        self.node.context.on_shutdown(self.on_exit)

    def on_enter(self) -> None:
        """Reset the survey and map, subscribe to sensors, and arm stop sources."""
        self.stop_planner = StopPlanner.existing(self.node)
        if self.stop_planner is None:
            raise ValueError("SearchMode requires a StopMode in the mission")
        self.mine_map = MineMap(
            self.params.association_radius, self.params.camera_offset_frd, self.params.ground_z
        )
        self.planner = SearchPlanner(
            self.params.altitude,
            self.params.world_origin_enu,
            self.mine_map,
            self.params.position_tolerance,
            self.params.ground_z,
        )
        self.perception = Perception(
            self.node, self.vehicle, self.params, self.mine_map, detector=self.detector
        )
        self._leg_active = False
        self._status, self._reason = "continue", "search active"
        self._elapsed = self._settling = self._planning_elapsed = 0.0
        self._last_flight_time = None
        self._completed_legs = 0
        self._running = True
        self.clock_time = None
        self.clock_sub = (
            self.node.create_subscription(Clock, "/clock", self._on_clock, qos_profile_sensor_data)
            if self.params.use_sim_clock
            else None
        )
        self.perception.start()
        self.log("Search starting with camera-footprint coverage and simulation mine detector")
        if self.trigger is not None:
            self.trigger.arm(self.params.stop_on)
            if self.rtk is not None:
                self.rtk.watch(True)
        # TODO: exchange mine observations and search assignments with other drones.
        # TODO: register per-drone local NED maps in a shared frame before merging them.

    def _on_clock(self, message) -> None:
        stamp = message.clock.sec + message.clock.nanosec * 1e-9
        if self.clock_time is None or stamp >= self.clock_time:
            self.clock_time = stamp

    def _publish_stop(self, state: np.ndarray) -> None:
        """Brake while waiting, without latching a mission stop."""
        self.stop_planner.publish(self.stop_planner.step(state))

    def _fail(self, reason: str) -> None:
        """Cancel planning and hand braking to the mission's StopMode."""
        self._status, self._reason = "stop", reason
        self.follower.cancel_planning()
        self.node.get_logger().error(f"Search failed: {reason}")
        self.stop_planner.engage()

    def _start_leg(self, state) -> None:
        """Select the next target and request a minimum-snap leg from the stopped drone."""
        self._target = self.planner.next_target(state[:3])
        if self._target is None:
            self._status, self._reason = "complete", "survey and return home complete"
            self.log(self._reason)
            self._publish_stop(state)
            return
        config = MinSnapConfig(
            keyframes=[self._target.model_copy(update={"mode": "scan"})],
            time_optimal=True,
            v_max={"scan": self.params.scan_speed},
            a_max={"scan": self.params.scan_acceleration},
        )
        self.follower.set_trajectory(config)
        self._settling = self._planning_elapsed = 0.0
        self._leg_active = True
        self.log(
            f"Leg {self._completed_legs + 1}: "
            f"NED ({self._target.x:.2f}, {self._target.y:.2f}, {self._target.z:.2f})"
        )

    def on_update(self, time_delta: float) -> None:
        """Prioritize braking, process imagery, and advance the survey one leg at a time."""
        dt = max(0.0, time_delta)
        pos = self.vehicle.local_position
        if pos is None:
            return
        state = np.array([pos.x, pos.y, pos.z, pos.vx, pos.vy, pos.vz])

        # Get a valid home ASAP
        if self.planner.home is None:
            self.planner.set_home(state[:3])

        # Stopping takes priority over camera, clock and survey processing.
        if self.check_status() == "stop":
            self.follower.cancel_planning()
            self._publish_stop(state)
            return

        # Keep the stop planner reference updated.
        self.stop_planner.step(state)

        # Read perception health before advancing the survey.
        self.perception.update()
        health = self.perception.status
        if health.state != "starting":
            self._elapsed += dt
        if health.state in ("stale", "failed"):
            self._fail(f"Perception unavailable: {health.reason}")
            return

        # DDS adjusts PX4 message timestamps to its agent's epoch; use Gazebo's
        # bridged clock directly. Camera deadlines remain wall-time.
        flight_dt = dt
        if self.params.use_sim_clock:
            if self.clock_time is None:
                self._publish_stop(state)
                if self._elapsed > self.params.camera_timeout:
                    self._fail(
                        "No simulation clock received; use_sim_clock=false is required on hardware"
                    )
                return
            flight_dt = (
                0.0
                if self._last_flight_time is None
                else max(0.0, self.clock_time - self._last_flight_time)
            )
            self._last_flight_time = self.clock_time

        if self._status != "continue":
            self._publish_stop(state)
            return
        if health.state != "ready":
            self._publish_stop(state)
            if self._elapsed > self.params.camera_timeout:
                self._fail(f"Perception startup timed out: {health.reason}")
            return
        try:
            if not self._leg_active:
                if np.linalg.norm(state[3:]) >= self.params.speed_tolerance:
                    self._publish_stop(state)
                    self._settling += flight_dt
                    if self._settling > self.params.settle_timeout:
                        self._fail("Aircraft did not stop before starting a leg")
                    return
                self._start_leg(state)
                if self._status != "continue":
                    return
            self.follower.on_update(flight_dt)
            if self.follower.trajectory is None:
                self._planning_elapsed += dt
                if self._planning_elapsed > self.params.planning_timeout:
                    self._fail("Minimum-snap planning timed out")
            if self.follower.check_status() == "complete":
                # Elapsed trajectory time alone does not confirm the drone has arrived.
                target = np.array([self._target.x, self._target.y, self._target.z])
                if (
                    np.linalg.norm(state[:3] - target) < self.params.position_tolerance
                    and np.linalg.norm(state[3:]) < self.params.speed_tolerance
                ):
                    self._completed_legs += 1
                    self._leg_active = False
                    self._settling = 0.0
                else:
                    self._settling += flight_dt
                    if self._settling > self.params.settle_timeout:
                        self._fail(
                            "Aircraft did not settle at the completed waypoint "
                            f"(error={np.linalg.norm(state[:3] - target):.2f} m, "
                            f"speed={np.linalg.norm(state[3:]):.2f} m/s)"
                        )
        except Exception as exc:
            self._fail(f"Trajectory execution failed: {exc}")

    def check_status(self) -> str:
        """Expose mission status, giving RTK/service stop triggers priority."""
        if self.trigger is not None and self.trigger.fired is not None:
            self._status, self._reason = "stop", f"Search stopped: {self.trigger.fired}"
        return self._status

    def on_exit(self) -> None:
        """Release subscriptions, then save the complete or interrupted mine map."""
        if not self._running:
            return
        self._running = False
        self.check_status()  # Capture a trigger fired between the final update and exit.
        if self.trigger is not None:
            self.trigger.disarm()
        if self.rtk is not None:
            self.rtk.watch(False)
        if self._status == "continue":
            self._reason = "search interrupted before completion"
        if self.clock_sub is not None:
            self.node.destroy_subscription(self.clock_sub)
            self.clock_sub = None
        self.perception.stop()
        self.follower.on_exit()
        path = (
            Path(self.params.output_path).expanduser()
            if self.params.output_path
            else Path("/tmp/iarc") / self.vehicle.name / "mine_map.json"
        )
        try:
            self.mine_map.save(
                path,
                {
                    "vehicle": self.vehicle.name,
                    "world_origin_enu": self.params.world_origin_enu,
                    **self.perception.metadata(),
                    "search_complete": self._status == "complete",
                    "reason": self._reason,
                    "completed_legs": self._completed_legs,
                },
            )
            self.log(
                f"Mine map saved: {path} ({len(self.mine_map.mines)} mines, "
                f"{self.perception.frames_processed} frames; detector={self.perception.detector_factory.name})"
            )
        except (OSError, ValueError) as exc:
            self.node.get_logger().error(f"Cannot save mine map to {path}: {exc}")
