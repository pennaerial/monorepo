"""Publishes a DroneState for a drone that isn't there, so a real drone can practise avoiding it
with nothing to hit. The ghost is placed in metres (NED) from a real drone's PX4 GPS origin, read
once when that origin is first valid, then stays fixed in the world like a real drone would.

Parked on uav_0's path, run on uav_0's Pi:
    ros2 run iarc_flight ghost_drone --ros-args -p vehicle:=uav_0 -p start:="[5.0, 3.0, -3.0]"
Mirroring uav_0: as far along start -> end as uav_0 is along its own path, so the two meet in the
middle like two drones flying matching paths:
    ros2 run iarc_flight ghost_drone --ros-args -p vehicle:=uav_0 -p mirror:=uav_0 \
        -p mirror_start:="[0.0, 0.0, -3.0]" -p mirror_end:="[10.0, 6.0, -3.0]" \
        -p start:="[0.0, 6.0, -3.0]" -p end:="[10.0, 0.0, -3.0]"
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np
import rclpy
from iarc_interfaces.msg import DroneState
from px4_msgs.msg import VehicleLocalPosition
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

from iarc_flight.runtime.drone_tracker import from_local, to_local
from iarc_flight.runtime.drones import SEND_PERIOD, SHARED_QOS
from iarc_flight.runtime.gps import PX4_QOS


@dataclass
class Mirror:
    """Puts the ghost as far along its line (start -> end) as another drone is along its own line
    (their_start -> their_end), all NED metres. Sideways dodges barely move the ghost: only
    progress along the line counts."""

    their_start: np.ndarray
    their_end: np.ndarray
    start: np.ndarray
    end: np.ndarray

    def at(self, p: np.ndarray, w: np.ndarray) -> tuple[np.ndarray, np.ndarray, float]:
        """(ghost position, ghost velocity, fraction along) for the other drone at p moving at w."""
        theirs = self.their_end - self.their_start
        length_sq = float(theirs @ theirs)
        f = float((p - self.their_start) @ theirs) / length_sq
        if f <= 0.0 or f >= 1.0:  # Not started or finished: park at that end
            f = min(max(f, 0.0), 1.0)
            return self.start + f * (self.end - self.start), np.zeros(3), f
        f_dot = float(w @ theirs) / length_sq  # 1/s, how fast the fraction grows
        return self.start + f * (self.end - self.start), f_dot * (self.end - self.start), f


class GhostDrone(Node):
    def __init__(self) -> None:
        super().__init__("ghost_drone")
        self.name = self.declare_parameter("name", "uav_9").value
        # Real drone whose PX4 GPS origin the metres are measured from
        self.vehicle = self.declare_parameter("vehicle", "uav_0").value
        start = self.declare_parameter("start", [0.0, 0.0, -3.0]).value  # m, NED from the origin
        end = self.declare_parameter("end", list(start)).value  # m, NED
        # Drone to mirror; empty parks the ghost at start. Its path is in the same frame
        self.mirror_name = self.declare_parameter("mirror", "").value
        their_start = self.declare_parameter("mirror_start", [0.0, 0.0, -3.0]).value  # m, NED
        their_end = self.declare_parameter("mirror_end", [10.0, 0.0, -3.0]).value  # m, NED
        self.mirror = Mirror(
            *(np.array(v, dtype=float) for v in (their_start, their_end, start, end))
        )
        # GPS errors to report, RTK fixed by default; the avoiding drone's margin grows with them
        self.eph = self.declare_parameter("eph", 0.02).value  # m
        self.epv = self.declare_parameter("epv", 0.03).value  # m

        self.origin: tuple[float, float, float] | None = None  # latched once, see module docstring
        self.theirs: DroneState | None = None  # latest state of the drone we mirror
        self.moving = self.arrived = False
        self.seq = 0

        self.pub = self.create_publisher(DroneState, f"/{self.name}/shared/state", SHARED_QOS)
        self.lpos_sub = self.create_subscription(
            VehicleLocalPosition,
            f"/{self.vehicle}/fmu/out/vehicle_local_position_v1",
            self.on_local_position,
            PX4_QOS,
        )
        if self.mirror_name:
            self.create_subscription(
                DroneState, f"/{self.mirror_name}/shared/state", self.on_mirror_state, SHARED_QOS
            )
        self.timer = self.create_timer(SEND_PERIOD, self.publish)

    def on_local_position(self, msg: VehicleLocalPosition) -> None:
        if self.origin is not None or not (msg.xy_global and msg.z_global):
            return
        self.origin = (msg.ref_lat, msg.ref_lon, msg.ref_alt)
        self.destroy_subscription(self.lpos_sub)
        self.get_logger().info(
            f"Ghost {self.name}: anchored to {self.vehicle}'s origin {self.origin}, "
            f"start {self.mirror.start.tolist()}, end {self.mirror.end.tolist()} m NED"
        )

    def on_mirror_state(self, msg: DroneState) -> None:
        self.theirs = msg

    def place(self) -> tuple[np.ndarray, np.ndarray]:
        """Where the ghost is now and how fast it moves, in NED from the origin."""
        if self.theirs is None:  # Parked, or not heard the drone we mirror yet
            return self.mirror.start.copy(), np.zeros(3)
        m = self.theirs
        p = to_local(m.lat, m.lon, m.alt, self.origin)
        position, velocity, f = self.mirror.at(p, np.asarray(m.velocity_ned, dtype=float))
        if not self.moving and f > 0.02:  # past hover drift at its start
            self.moving = True
            self.get_logger().info(
                f"Ghost {self.name}: {self.mirror_name} started its path, mirroring"
            )
        if not self.arrived and f >= 1.0:
            self.arrived = True
            self.get_logger().info(f"Ghost {self.name}: at its end, hovering")
        return position, velocity

    def publish(self) -> None:
        if self.origin is None:
            self.get_logger().info(
                f"Ghost {self.name}: waiting for {self.vehicle}'s GPS origin",
                throttle_duration_sec=1.0,
            )
            return
        position, velocity = self.place()
        msg = DroneState()
        msg.stamp = self.get_clock().now().to_msg()
        msg.vehicle_name = self.name
        msg.seq = self.seq
        msg.lat, msg.lon, msg.alt = from_local(position, self.origin)
        msg.eph, msg.epv = self.eph, self.epv
        msg.velocity_ned = velocity.tolist()
        self.pub.publish(msg)
        self.seq += 1


def main() -> None:
    rclpy.init()
    node = GhostDrone()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
