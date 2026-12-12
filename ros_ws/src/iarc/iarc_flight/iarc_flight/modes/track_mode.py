from typing import Literal

import numpy as np
from pydantic import Field
from rclpy.node import Node
from uav.vehicles.UAV import UAV
from vehicle_common.mode import Mode
from vehicle_common.mode_loader import register_mode

from iarc_flight.runtime.gps import RtkMonitor
from iarc_flight.runtime.stop import StopPlanner, StopTrigger
from iarc_flight.tracking import TrackParams as FollowerParams
from iarc_flight.tracking import TrajectoryFollower


class TrackParams(FollowerParams):
    """Trajectory settings plus the stop sources owned by TrackMode."""

    stop_on: list[Literal["service", "rtk_loss"]] = Field(default_factory=list)
    gps_topic: str | None = None  # None selects PX4's vehicle_gps_position.
    gps_timeout: float = Field(default=1.0, gt=0)


@register_mode(
    id="iarc_flight.TrackMode",
    params_cls=TrackParams,
    targets=[UAV],
    transition_labels=["complete", "stop"],
)
class TrackMode(Mode[UAV, TrackParams]):
    """Fly with the shared follower, handing triggered braking to StopMode."""

    transition_labels = ("complete", "stop")

    def initialize(self, node: Node, vehicle: UAV, params: TrackParams) -> None:
        """Prepare shared trajectory tracking and the configured stop monitors."""
        self.node = node
        self.vehicle = vehicle
        # Preserve direct callers that supply the original shared parameter model.
        self.params = TrackParams.model_validate(params.model_dump())
        self.follower = TrajectoryFollower()
        self.follower.initialize(node, vehicle, self.params)
        self.trigger = StopTrigger.get(node) if self.params.stop_on else None
        self.stop_planner = None
        self.rtk = (
            RtkMonitor.get(node, vehicle, self.params.gps_topic, self.params.gps_timeout)
            if "rtk_loss" in self.params.stop_on
            else None
        )

    def on_enter(self) -> None:
        """Connect the mission's braking solver and arm service/RTK stop sources."""
        if self.trigger is not None:
            self.stop_planner = StopPlanner.existing(self.node)
            if self.stop_planner is None:
                raise ValueError("A stoppable TrackMode requires a StopMode in the mission")
            self.trigger.arm(self.params.stop_on)
            if self.rtk is not None:
                self.rtk.watch(True)

    @property
    def stopping(self) -> bool:
        """Report whether an armed stop source has fired."""
        return self.trigger is not None and self.trigger.fired is not None

    def on_update(self, time_delta: float) -> None:
        """Publish braking references after a trigger; otherwise run the follower."""
        pos = self.vehicle.local_position
        if pos is None:
            self.node.get_logger().warning(
                "TrackMode not updating: no valid position", throttle_duration_sec=1.0
            )
            return
        state = np.array([pos.x, pos.y, pos.z, pos.vx, pos.vy, pos.vz])
        # Once triggered, never publish another normal trajectory setpoint.
        if self.stopping:
            self.follower.cancel_planning()
            self.stop_planner.publish(self.stop_planner.step(state))
            return
        self.follower.on_update(time_delta)
        # Keep a braking reference ready even while the follower holds for planning.
        self.step_stop(state)

    def step_stop(self, state: np.ndarray) -> None:
        """Prepare a braking reference for immediate publication if a trigger fires."""
        if self.stop_planner is not None:
            self.stop_planner.step(state)

    def on_exit(self) -> None:
        """Disarm monitoring and finish follower cleanup without resetting braking."""
        if self.trigger is not None:
            self.trigger.disarm()
        if self.rtk is not None:
            self.rtk.watch(False)
        self.follower.on_exit()

    def check_status(self) -> str:
        """Return the stop transition before considering trajectory completion."""
        if self.stopping:
            return "stop"
        return self.follower.check_status()
