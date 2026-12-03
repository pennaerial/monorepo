from rclpy.node import Node
from uav.vehicles.UAV import UAV
from vehicle_common.mode import Mode
from vehicle_common.mode_loader import register_mode

from iarc_flight.tracking import TrackParams, TrajectoryFollower


@register_mode(
    id="iarc_flight.TrackMode",
    params_cls=TrackParams,
    targets=[UAV],
    transition_labels=["complete"],
)
class TrackMode(Mode[UAV, TrackParams]):
    """Fly one configured trajectory using the shared follower."""

    def initialize(self, node: Node, vehicle: UAV, params: TrackParams) -> None:
        self.node = node
        self.vehicle = vehicle
        self.follower = TrajectoryFollower()
        self.follower.initialize(node, vehicle, params)

    def on_update(self, time_delta: float) -> None:
        self.follower.on_update(time_delta)

    def on_exit(self) -> None:
        self.follower.on_exit()

    def check_status(self) -> str:
        return self.follower.check_status()
