"""Publishes a DroneState for a drone that isn't there, so a real drone can practise avoiding it
with nothing to hit. The ghost is placed in metres (NED) from a real drone's PX4 GPS origin, read
once when that origin is first valid, then stays fixed in the world like a real drone would.

Parked on uav_0's path, run on uav_0's Pi:
    ros2 run iarc_flight ghost_drone --ros-args -p vehicle:=uav_0 -p start:="[5.0, 3.0, -3.0]"
Flying start -> end the way a mission's TrackMode would plan it, starting when uav_0 starts along
its own path (mirror_start -> mirror_end), so the two meet mid-path like two real drones:
    ros2 run iarc_flight ghost_drone --ros-args -p vehicle:=uav_0 -p mission:=iarc_drone_cbf_hw_1 \
        -p mirror:=uav_0 -p mirror_start:="[0.0, 0.0, -3.0]" -p mirror_end:="[10.0, 6.0, -3.0]" \
        -p start:="[0.0, 6.0, -3.0]" -p end:="[10.0, 0.0, -3.0]"
Once moving it ignores uav_0 and never dodges, so uav_0 does all the avoiding.
"""

from __future__ import annotations

import time

import numpy as np
import rclpy
import yaml
from iarc_interfaces.msg import DroneState
from px4_msgs.msg import VehicleLocalPosition
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from vehicle_common.mission_loader import get_mission_path

from iarc_flight.runtime.drone_tracker import from_local, to_local
from iarc_flight.runtime.drones import SEND_PERIOD, SHARED_QOS, SHARED_STATE_TOPIC
from iarc_flight.runtime.gps import PX4_QOS
from iarc_flight.trajectories.base import Trajectory
from iarc_flight.trajectories.min_snap import MinSnapConfig

STARTED = 0.02  # fraction along its path past which the mirrored drone has started (not drift)
PLAN_HORIZON = 20  # steps (2 s at SEND_PERIOD) of future plan published by the ghost


def progress(p: np.ndarray, a: np.ndarray, b: np.ndarray) -> float:
    """How far along the line a -> b the point p is: 0 at a, 1 at b, clamped. Moving across the
    line (a dodge) doesn't change it."""
    leg = b - a
    return float(np.clip((p - a) @ leg / (leg @ leg), 0.0, 1.0))


def ghost_trajectory(mission: dict, start: np.ndarray, end: np.ndarray) -> Trajectory:
    """The path the mission's TrackMode would plan from start, with its keyframes replaced by end:
    same speed and acceleration limits, so the same timing as a real drone flying it."""
    modes = mission["modes"].values()
    params = next(m["params"] for m in modes if m["mode"] == "iarc_flight.TrackMode")
    config = dict(params["trajectory"])
    last = config["keyframes"][-1]
    config["keyframes"] = [{**last, "x": end[0], "y": end[1], "z": end[2]}]
    return MinSnapConfig.model_validate(config).build(np.asarray(start, dtype=float), last["yaw"])


def time_at(trajectory: Trajectory, start: np.ndarray, end: np.ndarray, f: float) -> float:
    """First time the trajectory is a fraction f along start -> end, to start the ghost level with
    the drone it mirrors."""
    for t in np.arange(0.0, trajectory.total_time, 0.05):
        if progress(trajectory.sample(t).position, start, end) >= f:
            return float(t)
    return trajectory.total_time


class GhostDrone(Node):
    def __init__(self) -> None:
        super().__init__("ghost_drone")
        self.name = self.declare_parameter("name", "uav_99").value
        # Real drone whose PX4 GPS origin the metres are measured from
        self.vehicle = self.declare_parameter("vehicle", "uav_0").value
        self.start = np.array(self.declare_parameter("start", [0.0, 0.0, -3.0]).value, dtype=float)
        self.end = np.array(self.declare_parameter("end", self.start.tolist()).value, dtype=float)
        # Drone whose start along mirror_start -> mirror_end starts the ghost; empty parks it
        self.mirror = self.declare_parameter("mirror", "").value
        self.mirror_start, self.mirror_end = (
            np.array(self.declare_parameter(name, default).value, dtype=float)
            for name, default in (
                ("mirror_start", [0.0, 0.0, -3.0]),
                ("mirror_end", [10.0, 0.0, -3.0]),
            )
        )
        # Mission whose TrackMode trajectory settings (limits, timing) the ghost flies with
        mission = self.declare_parameter("mission", "").value
        # GPS errors to report, RTK fixed by default; the avoiding drone's margin grows with them
        self.eph = self.declare_parameter("eph", 0.02).value  # m
        self.epv = self.declare_parameter("epv", 0.03).value  # m
        self.armed = bool(self.declare_parameter("armed", True).value)

        self.trajectory: Trajectory | None = None
        if self.mirror:
            if not mission:
                raise ValueError("mirror needs mission, to plan the ghost's path like a real drone")
            with open(get_mission_path(mission, "iarc_flight")) as f:
                self.trajectory = ghost_trajectory(yaml.safe_load(f), self.start, self.end)
            self.get_logger().info(
                f"Ghost {self.name}: {mission}'s path planned, {self.trajectory.total_time:.1f} s"
            )

        self.origin: tuple[float, float, float] | None = None  # latched once, see module docstring
        self.t_start: float | None = None  # s, our clock's time at the ghost's path start
        self.arrived = False
        self.seq = 0

        self.pub = self.create_publisher(DroneState, SHARED_STATE_TOPIC, SHARED_QOS)
        self.lpos_sub = self.create_subscription(
            VehicleLocalPosition,
            f"/{self.vehicle}/fmu/out/vehicle_local_position_v1",
            self.on_local_position,
            PX4_QOS,
        )
        if self.mirror:
            self.create_subscription(
                DroneState, SHARED_STATE_TOPIC, self.on_mirror_state, SHARED_QOS
            )
        self.timer = self.create_timer(SEND_PERIOD, self.publish)

    def now(self) -> float:
        return time.monotonic()

    def on_local_position(self, msg: VehicleLocalPosition) -> None:
        if self.origin is not None or not (msg.xy_global and msg.z_global):
            return
        self.origin = (msg.ref_lat, msg.ref_lon, msg.ref_alt)
        self.destroy_subscription(self.lpos_sub)
        self.get_logger().info(
            f"Ghost {self.name}: anchored to {self.vehicle}'s origin {self.origin}, "
            f"start {self.start.tolist()}, end {self.end.tolist()} m NED"
        )

    def on_mirror_state(self, msg: DroneState) -> None:
        """Starts the ghost's clock once the mirrored drone is under way, level with it."""
        if msg.vehicle_name != self.mirror or self.t_start is not None or self.origin is None:
            return
        p = to_local(msg.lat, msg.lon, msg.alt, self.origin)
        f = progress(p, self.mirror_start, self.mirror_end)
        if f > STARTED:
            self.t_start = self.now() - time_at(self.trajectory, self.start, self.end, f)
            self.get_logger().info(f"Ghost {self.name}: {self.mirror} started its path, flying")

    def place(self) -> tuple[np.ndarray, np.ndarray]:
        """Where the ghost is now and how fast it moves, in NED from the origin."""
        if self.t_start is None:  # Parked, or the mirrored drone hasn't started yet
            return self.start.copy(), np.zeros(3)
        t = self.now() - self.t_start
        if not self.arrived and self.trajectory.done(t):
            self.arrived = True
            self.get_logger().info(f"Ghost {self.name}: at its end, hovering")
        point = self.trajectory.sample(t)
        return np.asarray(point.position, dtype=float), np.asarray(point.velocity, dtype=float)

    def publish(self) -> None:
        if self.origin is None:
            self.get_logger().info(
                f"Ghost {self.name}: waiting for {self.vehicle}'s GPS origin",
                throttle_duration_sec=1.0,
            )
            return
        position, velocity = self.place()
        if self.t_start is not None and self.trajectory is not None:
            t0 = self.now() - self.t_start
            future = np.array(
                [
                    self.trajectory.sample(t0 + k * SEND_PERIOD).position
                    for k in range(PLAN_HORIZON + 1)
                ]
            ).T
            offsets = future - position[:, None]
        else:
            offsets = np.zeros((3, PLAN_HORIZON + 1))
        msg = DroneState()
        msg.stamp = self.get_clock().now().to_msg()
        msg.vehicle_name = self.name
        msg.seq = self.seq
        msg.armed = self.armed
        msg.tracking = False  # Ghost never yields, so every real drone avoids it
        msg.lat, msg.lon, msg.alt = from_local(position, self.origin)
        msg.eph, msg.epv = self.eph, self.epv
        msg.velocity_ned = velocity.tolist()
        msg.plan_dt = float(SEND_PERIOD)
        msg.plan_north = offsets[0].astype(np.float32).tolist()
        msg.plan_east = offsets[1].astype(np.float32).tolist()
        msg.plan_down = offsets[2].astype(np.float32).tolist()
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
