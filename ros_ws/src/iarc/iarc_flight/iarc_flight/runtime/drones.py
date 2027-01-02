"""Shares this drone's position on /<name>/shared/state and predicts the other drones' paths for the CBF."""

from __future__ import annotations

from typing import Any

import numpy as np
from iarc_interfaces.msg import DroneState
from rclpy.qos import QoSDurabilityPolicy, QoSHistoryPolicy, QoSProfile, QoSReliabilityPolicy

from iarc_flight.controllers.base import DronePrediction
from iarc_flight.runtime import per_node
from iarc_flight.runtime.drone_tracker import DroneTracker

SEND_PERIOD = 0.1  # s, between our DroneStates: the MPC's rate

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

        # A drone silent for timeout s is ignored. Gaps over 1.5 send periods mean a missed
        # message: halfway between a normal gap and a gap with one message lost
        self.tracker = DroneTracker(timeout=0.5, gap_warn=1.5 * SEND_PERIOD)
        self.subs: dict[str, Any] = {}  # name -> subscription, one per drone we listen to

        self.pub = node.create_publisher(DroneState, f"/{vehicle.name}/shared/state", SHARED_QOS)

        self.timer = node.create_timer(SEND_PERIOD, self.publish)
        self.link_timer = node.create_timer(SEND_PERIOD, self.check_links)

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

    def follow(self, names: list[str]) -> None:
        """Listen to these drones' shared state, safe to call again with more names."""
        for name in names:
            if name == self.vehicle.name or name in self.subs:
                continue  # Never ourselves, never twice
            self.subs[name] = self.node.create_subscription(
                DroneState, f"/{name}/shared/state", self.on_state, SHARED_QOS
            )

    def on_state(self, msg: DroneState) -> None:
        now = self.node.get_clock().now().nanoseconds * 1e-9
        name = msg.vehicle_name
        link = self.tracker.update(msg, now)
        if link is None:
            self.node.get_logger().warning(
                f"Drone link: {name} sent a non-finite DroneState, ignored",
                throttle_duration_sec=1.0,
            )
        elif link.count == 1:
            self.node.get_logger().info(f"Drone link: {name} first heard")
        elif link.gap > self.tracker.timeout:
            self.node.get_logger().info(
                f"Drone link: {name} back after {link.gap:.1f} s silent "
                f"({link.dropouts} dropouts so far)"
            )
        elif link.gap > self.tracker.gap_warn:
            # Throttled, so the running totals carry what the dropped lines would have said
            self.node.get_logger().warning(
                f"Drone link: {name} gap {link.gap * 1000:.0f} ms ({link.gaps} gaps over "
                f"{self.tracker.gap_warn * 1000:.0f} ms, worst {link.worst_gap * 1000:.0f} ms)",
                throttle_duration_sec=1.0,
            )

    def check_links(self) -> None:
        """Logs each drone that just went silent, once per dropout."""
        now = self.node.get_clock().now().nanoseconds * 1e-9
        for name in self.tracker.went_silent(now):
            self.node.get_logger().warning(
                f"Drone link: {name} silent for {self.tracker.timeout:.1f} s"
            )

    def log_links(self) -> None:
        """Logs how well each drone we follow was heard, and which never were."""
        for line in self.tracker.summary():
            self.node.get_logger().info(f"Drone link: {line}")
        for name in self.tracker.unheard(list(self.subs)):
            self.node.get_logger().info(f"Drone link: {name} never heard")

    def _frame(self) -> tuple[tuple[float, float, float], np.ndarray, float] | None:
        """(our EKF origin, our position, now) for the tracker, or None without a valid GPS origin."""
        lpos = self.vehicle.local_position
        if lpos is None or not (lpos.xy_global and lpos.z_global):
            self.node.get_logger().warning(
                "No GPS origin yet: can't place other drones", throttle_duration_sec=1.0
            )
            return None
        origin = (lpos.ref_lat, lpos.ref_lon, lpos.ref_alt)
        p_now = np.array([lpos.x, lpos.y, lpos.z])
        now = self.node.get_clock().now().nanoseconds * 1e-9
        return origin, p_now, now

    def predictions(self, dt: float, horizon: int, max_drones: int) -> list[DronePrediction] | None:
        """Other drones' predicted positions in our local NED for controller.step(drones=...)."""
        frame = self._frame()
        if frame is None:
            return None  # Can't place other drones in our frame: unknown, not "nobody"
        origin, p_now, now = frame
        lpos = self.vehicle.local_position  # _frame checked it, and it carries our GPS error
        own_error = (lpos.eph, lpos.epv)
        return self.tracker.predictions(now, origin, p_now, dt, horizon, max_drones, own_error)

    def has_origin(self) -> bool:
        """True once PX4 has a valid GPS origin to place other drones with (warns while it hasn't)."""
        return self._frame() is not None

    def lost(self, min_height: float) -> list[str]:
        """Drones that went silent while last seen above min_height; empty without a GPS origin."""
        frame = self._frame()
        if frame is None:
            return []  # predictions() already returned None and fired the stop
        origin, _, now = frame
        return self.tracker.lost(now, origin, min_height)

    def unheard(self, names: list[str]) -> list[str]:
        """Drones in names (other than us) we have never heard from."""
        return self.tracker.unheard([name for name in names if name != self.vehicle.name])
