"""Publishes a DroneState for a drone that isn't there, so a real drone can practise avoiding it
with nothing to hit. The ghost is placed in metres (NED) from a real drone's PX4 GPS origin, read
once when that origin is first valid, then stays fixed in the world like a real drone would.

Stationary on uav_0's path, run on uav_0's Pi:
    ros2 run iarc_flight ghost_drone --ros-args -p vehicle:=uav_0 -p start:="[5.0, 3.0, -3.0]"
Flying start to end at speed once uav_0 climbs past trigger_height:
    ros2 run iarc_flight ghost_drone --ros-args -p vehicle:=uav_0 -p wait_for:=uav_0 \
        -p start:="[0.0, 6.0, -3.0]" -p end:="[10.0, 0.0, -3.0]" -p speed:=0.5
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
class GhostPath:
    """Straight line from start to end (NED, m) at speed, then hovering at end. Stationary at
    start if end is start or speed is 0."""

    start: np.ndarray
    end: np.ndarray
    speed: float  # m/s

    @property
    def duration(self) -> float:
        """s from start to end, 0 when stationary."""
        length = float(np.linalg.norm(self.end - self.start))
        return length / self.speed if length > 0.0 and self.speed > 0.0 else 0.0

    def at(self, t: float) -> tuple[np.ndarray, np.ndarray]:
        """(position, velocity) in NED t seconds after it started moving."""
        if self.duration == 0.0 or t <= 0.0:
            return self.start.copy(), np.zeros(3)
        if t >= self.duration:
            return self.end.copy(), np.zeros(3)
        velocity = (self.end - self.start) / self.duration
        return self.start + velocity * t, velocity


class GhostDrone(Node):
    def __init__(self) -> None:
        super().__init__("ghost_drone")
        self.name = self.declare_parameter("name", "uav_9").value
        # Real drone whose PX4 GPS origin the offsets are measured from
        self.vehicle = self.declare_parameter("vehicle", "uav_0").value
        start = self.declare_parameter("start", [0.0, 0.0, -3.0]).value  # m, NED from the origin
        end = self.declare_parameter("end", list(start)).value  # m, NED; same as start: stationary
        self.path = GhostPath(
            np.array(start, dtype=float),
            np.array(end, dtype=float),
            self.declare_parameter("speed", 0.5).value,
        )
        # Drone whose climb past trigger_height starts the ghost moving; empty starts at once
        self.wait_for = self.declare_parameter("wait_for", "").value
        self.trigger_height = self.declare_parameter("trigger_height", 2.5).value  # m above origin
        # GPS errors to report, RTK fixed by default; the avoiding drone's margin grows with them
        self.eph = self.declare_parameter("eph", 0.02).value  # m
        self.epv = self.declare_parameter("epv", 0.03).value  # m

        self.origin: tuple[float, float, float] | None = None  # latched once, see module docstring
        self.started: float | None = None  # s, when it started moving
        self.arrived = False
        self.seq = 0

        self.pub = self.create_publisher(DroneState, f"/{self.name}/shared/state", SHARED_QOS)
        self.lpos_sub = self.create_subscription(
            VehicleLocalPosition,
            f"/{self.vehicle}/fmu/out/vehicle_local_position_v1",
            self.on_local_position,
            PX4_QOS,
        )
        if self.wait_for:
            self.create_subscription(
                DroneState, f"/{self.wait_for}/shared/state", self.on_trigger_state, SHARED_QOS
            )
        self.timer = self.create_timer(SEND_PERIOD, self.publish)

    def now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def on_local_position(self, msg: VehicleLocalPosition) -> None:
        if self.origin is not None or not (msg.xy_global and msg.z_global):
            return
        self.origin = (msg.ref_lat, msg.ref_lon, msg.ref_alt)
        self.destroy_subscription(self.lpos_sub)
        if not self.wait_for:
            self.started = self.now()  # nothing to wait for: start moving now
        self.get_logger().info(
            f"Ghost {self.name}: anchored to {self.vehicle}'s origin {self.origin}, "
            f"start {self.path.start.tolist()}, end {self.path.end.tolist()} m NED"
        )

    def on_trigger_state(self, msg: DroneState) -> None:
        if self.started is not None or self.origin is None:
            return
        height = -to_local(msg.lat, msg.lon, msg.alt, self.origin)[2]
        if height > self.trigger_height:
            self.started = self.now()
            self.get_logger().info(
                f"Ghost {self.name}: {msg.vehicle_name} at {height:.1f} m, moving"
            )

    def publish(self) -> None:
        if self.origin is None:
            self.get_logger().info(
                f"Ghost {self.name}: waiting for {self.vehicle}'s GPS origin",
                throttle_duration_sec=1.0,
            )
            return
        t = self.now() - self.started if self.started is not None else 0.0
        position, velocity = self.path.at(t)
        if not self.arrived and 0.0 < self.path.duration <= t:
            self.arrived = True
            self.get_logger().info(f"Ghost {self.name}: at its end, hovering")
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
