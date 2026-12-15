"""Shares this drone's position on /<name>/shared/state and predicts the other drones' paths for the CBF."""

from __future__ import annotations

from typing import Any

from iarc_interfaces.msg import DroneState
from rclpy.qos import QoSDurabilityPolicy, QoSHistoryPolicy, QoSProfile, QoSReliabilityPolicy

from iarc_flight.runtime import per_node

# Only the newest position matters: drop lost ones, never replay old ones to a late joiner
SHARED_QOS = QoSProfile(
    reliability=QoSReliabilityPolicy.BEST_EFFORT,
    durability=QoSDurabilityPolicy.VOLATILE,
    history=QoSHistoryPolicy.KEEP_LAST,
    depth=1,
)


class DroneShare:
    """Publishes this drone's DroneState and keeps the latest one from each other drone."""

    @classmethod
    def get(cls, node: Any, vehicle: Any) -> DroneShare:
        return per_node(node, "drone_share", lambda: cls(node, vehicle))

    def __init__(self, node: Any, vehicle: Any) -> None:
        self.node = node
        self.vehicle = vehicle
        self.seq = 0  # Counts our messages, so receivers can spot gaps
        self.pub = node.create_publisher(DroneState, f"/{vehicle.name}/shared/state", SHARED_QOS)
        self.timer = node.create_timer(0.1, self.publish)  # 10 Hz, the MPC's rate

    def publish(self) -> None:
        gpos, lpos = self.vehicle.global_position, self.vehicle.local_position
        if gpos is None or lpos is None or not (gpos.lat_lon_valid and gpos.alt_valid):
            return  # No trustworthy position yet, say nothing rather than something wrong
        msg = DroneState()
        msg.stamp = self.node.get_clock().now().to_msg()
        msg.vehicle_name = self.vehicle.name
        msg.seq = self.seq
        msg.lat, msg.lon, msg.alt = gpos.lat, gpos.lon, gpos.alt
        msg.eph, msg.epv = gpos.eph, gpos.epv
        msg.velocity_ned = [lpos.vx, lpos.vy, lpos.vz]
        self.pub.publish(msg)
        self.seq += 1
