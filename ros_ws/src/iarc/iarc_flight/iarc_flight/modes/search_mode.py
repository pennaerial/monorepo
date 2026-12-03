"""Single-drone IARC supervisor: survey policy -> minimum snap -> controller."""

from collections import deque
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
from typing import Literal

import numpy as np
from pydantic import ConfigDict, Field, PositiveFloat
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import CameraInfo, Image
from uav.vehicles.UAV import UAV
from vehicle_common.mode import Mode
from vehicle_common.mode_loader import ParamsBase, register_mode

from iarc_flight.controllers.feedforward import FeedforwardConfig
from iarc_flight.mapping import FrameContext, MineMap, PlaceholderDetector, project_detection
from iarc_flight.runtime.gps import RtkMonitor
from iarc_flight.runtime.stop import StopPlanner, StopTrigger
from iarc_flight.search import survey_path
from iarc_flight.tracking import ControllerConfig, TrackParams, TrajectoryFollower
from iarc_flight.trajectories.min_snap import Keyframe, MinSnapConfig


class SearchParams(ParamsBase):
    model_config = ConfigDict(extra="forbid", allow_inf_nan=False)

    altitude: PositiveFloat = 3.0
    scan_speed: PositiveFloat = 2.0
    scan_acceleration: PositiveFloat = 1.5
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
    camera_timeout: PositiveFloat = 10.0
    planning_timeout: PositiveFloat = 30.0
    image_topic: str = "camera"
    camera_info_topic: str = "camera_info"
    use_sim_clock: bool = True  # False on hardware; DDS rewrites PX4 timestamps during sync.


@register_mode(
    id="iarc_flight.SearchMode",
    params_cls=SearchParams,
    targets=[UAV],
    transition_labels=["complete", "failed", "stop"],
)
class SearchMode(Mode[UAV, SearchParams]):
    """Main single-drone search mode; the detector intentionally returns no mines yet."""

    transition_labels = ("complete", "failed", "stop")

    def initialize(self, node, vehicle: UAV, params: SearchParams) -> None:
        """Prepare the follower, detector, and RTK/stop helpers at mission load."""
        self.node, self.vehicle, self.params = node, vehicle, params
        self.follower = TrajectoryFollower()
        # A valid initial config; no trajectory is executed until a leg is selected.
        initial = MinSnapConfig(keyframes=[Keyframe(x=0, y=0, z=-params.altitude, yaw=0, T=1)])
        self.follower.initialize(
            node, vehicle, TrackParams(trajectory=initial, controller=params.controller)
        )
        self.detector = PlaceholderDetector()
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
        if self.trigger is not None:
            self.stop_planner = StopPlanner.existing(self.node)
            if self.stop_planner is None:
                raise ValueError("A stoppable SearchMode requires a StopMode in the mission")
        self.mine_map = MineMap(self.params.association_radius)
        self._queue = deque(survey_path(self.params.altitude, self.params.world_origin_enu))
        self._pending_path = None
        self._leg_active = False
        self._returning = False
        self._home = None
        self._hold = None
        self._status = "continue"
        self._reason = "search active"
        self._elapsed = self._settling = self._planning_elapsed = 0.0
        self._clock_time = self._last_flight_time = None
        self._completed_legs = 0
        self._camera_info = None
        self._latest_frame = None
        self._camera_seen = False
        self._frames_received = self._frames_processed = self._detection_errors = 0
        self._detection_future = None
        self._executor = ThreadPoolExecutor(max_workers=1, thread_name_prefix="iarc_detection")
        self._running = True
        self._image_sub = self.node.create_subscription(
            Image, self.params.image_topic, self._on_image, qos_profile_sensor_data
        )
        self._info_sub = self.node.create_subscription(
            CameraInfo, self.params.camera_info_topic, self._on_camera_info, qos_profile_sensor_data
        )
        self._clock_sub = (
            self.node.create_subscription(Clock, "/clock", self._on_clock, qos_profile_sensor_data)
            if self.params.use_sim_clock
            else None
        )
        self.log("Search starting: 7 lanes; placeholder detector, so no mines will be inferred")
        if self.trigger is not None:
            self.trigger.arm(self.params.stop_on)
            if self.rtk is not None:
                self.rtk.watch(True)
        # TODO: exchange mine observations and search assignments with other drones.
        # TODO: register per-drone local NED maps in a shared frame before merging them.

    def replace_path(self, waypoints: list[Keyframe]) -> None:
        """Queue remaining local-NED targets; latest request wins at the next stop.

        Call from the mode manager's ROS executor, not the detection worker. An
        empty path finishes the survey and returns home. Return-home is automatic.
        """
        if not self._running or self._status != "continue":
            raise RuntimeError("Search mode is not active")
        validated = [Keyframe.model_validate(k).model_copy(deep=True) for k in waypoints]
        if any(
            not np.all(np.isfinite([k.x, k.y, k.z, k.yaw])) or k.z >= self.params.ground_z
            for k in validated
        ):
            raise ValueError("Replacement targets must be finite and above the NED ground plane")
        self._pending_path = validated

    def _on_camera_info(self, message: CameraInfo) -> None:
        """Keep valid camera intrinsics for projecting detections onto the ground."""
        if self._running and message.width > 0 and message.height > 0:
            if np.all(np.isfinite(message.k)) and message.k[0] > 0 and message.k[4] > 0:
                self._camera_info = message

    def _on_clock(self, message: Clock) -> None:
        """Record monotonic Gazebo time for advancing flight trajectories."""
        if self._running:
            now = message.clock.sec + message.clock.nanosec * 1e-9
            # Ignore delayed clock messages; never count the same interval twice.
            if self._clock_time is None or now >= self._clock_time:
                self._clock_time = now

    def _on_image(self, image: Image) -> None:
        """Pair the latest image with calibration and the current vehicle pose."""
        if not self._running:
            return
        self._frames_received += 1
        info = self._camera_info
        pos, attitude = self.vehicle.local_position, self.vehicle.vehicle_attitude
        if info is None or pos is None or attitude is None:
            return
        if image.width != info.width or image.height != info.height:
            return
        context = FrameContext(
            stamp=image.header.stamp.sec + image.header.stamp.nanosec * 1e-9,
            position=(pos.x, pos.y, pos.z),
            attitude=tuple(attitude.q),
            k=tuple(info.k),
            width=info.width,
            height=info.height,
        )
        # Snapshot latest pose at receipt; exact exposure/telemetry synchronization is future work.
        self._latest_frame = (image, context)
        self._camera_seen = True

    def _process_images(self) -> None:
        """Fuse finished detections and submit the newest frame when the worker is free."""
        future = self._detection_future
        if future is not None and future.done():
            self._detection_future = None
            try:
                context, detections = future.result()
                self._frames_processed += 1
                for detection in detections:
                    point = project_detection(
                        detection, context, self.params.camera_offset_frd, self.params.ground_z
                    )
                    if point is not None:
                        self.mine_map.observe(point, detection.confidence, context.stamp)
            except Exception as exc:
                self._detection_errors += 1
                self.node.get_logger().warning(f"Mine detection frame failed: {exc}")
        if self._detection_future is None and self._latest_frame is not None:
            image, context = self._latest_frame
            self._latest_frame = None
            self._detection_future = self._executor.submit(self._detect, image, context)

    def _detect(self, image, context):
        """Run detection off the flight loop, retaining the frame's pose snapshot."""
        return context, self.detector.detect(image, context)

    def _publish_hold(self) -> None:
        """Request a stationary, north-facing hold at the stored NED position."""
        if self._hold is not None:
            self.vehicle.publish_trajectory_setpoint(self._hold, np.zeros(3), np.zeros(3), 0.0)

    def _fail(self, reason: str) -> None:
        """Cancel planning, hold position, and report failure for the landing transition."""
        self._status, self._reason = "failed", reason
        self.follower.cancel_planning()
        pos = self.vehicle.local_position
        if pos is not None and np.all(np.isfinite([pos.x, pos.y, pos.z])):
            self._hold = np.array([pos.x, pos.y, pos.z])
        self.node.get_logger().error(f"Search failed: {reason}")
        self._publish_hold()

    def _start_leg(self, state) -> None:
        """Select the next target and request a minimum-snap leg from the stopped drone."""
        if self._pending_path is not None:
            self._queue = deque(self._pending_path)
            self._pending_path = None
            self._returning = False
        while True:
            if not self._queue:
                if self._returning:
                    self._status, self._reason = "complete", "survey and return home complete"
                    self.log(self._reason)
                    self._publish_hold()
                    return
                self._returning = True
                # Return automatically after the final survey target.
                self._queue.append(self._home)
            self._target = self._queue.popleft()
            target = np.array([self._target.x, self._target.y, self._target.z])
            if np.linalg.norm(state[:3] - target) >= self.params.position_tolerance:
                break
        config = MinSnapConfig(
            keyframes=[self._target.model_copy(update={"mode": "scan"})],
            time_optimal=True,
            v_max={"scan": self.params.scan_speed},
            a_max={"scan": self.params.scan_acceleration},
        )
        self.follower.set_trajectory(config)
        self._hold = state[:3].copy()
        self._settling = self._planning_elapsed = 0.0
        self._leg_active = True
        self.log(
            f"Leg {self._completed_legs + 1}: "
            f"NED ({self._target.x:.2f}, {self._target.y:.2f}, {self._target.z:.2f})"
        )

    def on_update(self, time_delta: float) -> None:
        """Prioritize braking, process imagery, and advance the survey one leg at a time."""
        # RTK/service stopping takes priority over camera, clock and survey holds.
        if self.check_status() == "stop":
            self.follower.cancel_planning()
            pos = self.vehicle.local_position
            if pos is not None:
                state = np.array([pos.x, pos.y, pos.z, pos.vx, pos.vy, pos.vz])
                if np.all(np.isfinite(state)):
                    self.stop_planner.publish(self.stop_planner.step(state))
            return
        self._process_images()
        dt = max(0.0, time_delta)
        self._elapsed += dt
        pos = self.vehicle.local_position
        if pos is None:
            self._publish_hold()
            return
        state = np.array([pos.x, pos.y, pos.z, pos.vx, pos.vy, pos.vz])
        if not np.all(np.isfinite(state)):
            self._publish_hold()
            return
        if self.stop_planner is not None:
            self.stop_planner.step(state)
        # DDS adjusts PX4 message timestamps to its agent's epoch; use Gazebo's
        # bridged clock directly. Worker/camera deadlines remain wall-time.
        flight_dt = dt
        if self.params.use_sim_clock:
            if self._clock_time is None:
                if self._home is None:
                    self._hold = state[:3].copy()
                self._publish_hold()
                if self._elapsed > self.params.camera_timeout:
                    self._fail(
                        "No simulation clock received; use_sim_clock=false is required on hardware"
                    )
                return
            flight_dt = (
                0.0
                if self._last_flight_time is None
                else max(0.0, self._clock_time - self._last_flight_time)
            )
            self._last_flight_time = self._clock_time
        if self._home is None:
            self._hold = state[:3].copy()
            self._home = Keyframe(x=pos.x, y=pos.y, z=pos.z, yaw=0.0, mode="scan")
        if self._status != "continue":
            self._publish_hold()
            return
        if not self._camera_seen:
            self._publish_hold()
            if self._elapsed > self.params.camera_timeout:
                self._fail("No calibrated camera frames received before camera_timeout")
            return
        try:
            if not self._leg_active:
                if np.linalg.norm(state[3:]) >= self.params.speed_tolerance:
                    self._publish_hold()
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
                    self._hold = target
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
        """Release sensors and workers, then save the complete or interrupted mine map."""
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
        for subscription in (self._image_sub, self._info_sub, self._clock_sub):
            if subscription is not None:
                self.node.destroy_subscription(subscription)
        self._latest_frame = None
        # Consume an already completed result, but never wait for image processing during flight.
        self._process_images()
        if self._detection_future is not None:
            self._detection_future.cancel()
        self._executor.shutdown(wait=False, cancel_futures=True)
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
                    "detector": self.detector.name,
                    "detection_available": self.detector.available,
                    "search_complete": self._status == "complete",
                    "reason": self._reason,
                    "frames_received": self._frames_received,
                    "frames_processed": self._frames_processed,
                    "detection_errors": self._detection_errors,
                    "completed_legs": self._completed_legs,
                },
            )
            self.log(
                f"Mine map saved: {path} ({len(self.mine_map.mines)} mines, "
                f"{self._frames_processed} frames; detector={self.detector.name})"
            )
        except (OSError, ValueError) as exc:
            self.node.get_logger().error(f"Cannot save mine map to {path}: {exc}")
