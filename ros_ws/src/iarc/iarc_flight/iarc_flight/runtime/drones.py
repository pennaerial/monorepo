"""Shares this drone's state on /shared/drone_state and predicts other drones' paths for the CBF."""

from __future__ import annotations

import time
from collections.abc import Callable
from typing import Any

import numpy as np
from iarc_interfaces.msg import DroneState
from px4_msgs.msg import VehicleStatus
from rclpy.qos import QoSDurabilityPolicy, QoSHistoryPolicy, QoSProfile, QoSReliabilityPolicy

from iarc_flight.controllers.base import DronePrediction
from iarc_flight.runtime import per_node
from iarc_flight.runtime.drone_tracker import DroneTracker

SHARED_STATE_TOPIC = "/shared/drone_state"
SEND_PERIOD = 0.1  # s, between our DroneStates: the MPC's rate
LOST_MIN_HEIGHT = 0.5  # m, silent drones below this are on the ground (e.g. just landed)

# Best effort and volatile so lost packets aren't resent and late joiners don't get stale states.
# Depth > 1 because every drone publishes on the same topic, so bursts arriving during one tick
# must not overwrite each other in the receive queue before the executor drains them.
SHARED_QOS = QoSProfile(
    reliability=QoSReliabilityPolicy.BEST_EFFORT,
    durability=QoSDurabilityPolicy.VOLATILE,
    history=QoSHistoryPolicy.KEEP_LAST,
    depth=20,
)


class DroneShare:
    """Publishes this drone's DroneState and discovers other drones on the shared topic."""

    @classmethod
    def get(cls, node: Any, vehicle: Any) -> DroneShare:
        return per_node(node, "drone_share", lambda: cls(node, vehicle))

    def __init__(
        self,
        node: Any,
        vehicle: Any,
        clock: Callable[[], float] = time.monotonic,
    ) -> None:
        self.node = node
        self.vehicle = vehicle
        self.clock = clock
        self.seq = 0  # Counts our messages, so receivers can spot gaps
        self._last_gpos_ts: int | None = None
        self._last_lpos_ts: int | None = None

        # A drone silent for timeout s is ignored. Gaps over 1.5 send periods mean a missed
        # message: halfway between a normal gap and a gap with one message lost
        self.tracker = DroneTracker(timeout=0.5, gap_warn=1.5 * SEND_PERIOD)

        self.pub = node.create_publisher(DroneState, SHARED_STATE_TOPIC, SHARED_QOS)
        self.sub = node.create_subscription(
            DroneState, SHARED_STATE_TOPIC, self.on_state, SHARED_QOS
        )

        self.timer = node.create_timer(SEND_PERIOD, self.publish)
        self.link_timer = node.create_timer(SEND_PERIOD, self.check_links)

    def publish(self) -> None:
        gpos, lpos = self.vehicle.global_position, self.vehicle.local_position
        if (
            gpos is None
            or lpos is None
            or self.vehicle.arm_state is None
            or not (gpos.lat_lon_valid and gpos.alt_valid)
        ):
            return  # No trustworthy position or arm state yet, say nothing rather than something wrong
        # PX4 publishes both topics at 50 Hz; if either timestamp stopped advancing, PX4 or the
        # DDS bridge went silent and we must stop broadcasting instead of re-stamping stale data.
        if gpos.timestamp == self._last_gpos_ts or lpos.timestamp == self._last_lpos_ts:
            self.node.get_logger().warning(
                "PX4 position unchanged: not republishing stale DroneState",
                throttle_duration_sec=1.0,
            )
            return
        self._last_gpos_ts, self._last_lpos_ts = gpos.timestamp, lpos.timestamp

        msg = DroneState()
        msg.stamp = self.node.get_clock().now().to_msg()
        msg.vehicle_name = self.vehicle.name
        msg.seq = self.seq
        msg.armed = self.vehicle.arm_state == VehicleStatus.ARMING_STATE_ARMED
        msg.lat, msg.lon, msg.alt = gpos.lat, gpos.lon, gpos.alt
        msg.eph, msg.epv = gpos.eph, gpos.epv
        msg.velocity_ned = [lpos.vx, lpos.vy, lpos.vz]
        self.pub.publish(msg)
        self.seq += 1

    def on_state(self, msg: DroneState) -> None:
        if msg.vehicle_name == self.vehicle.name:
            return  # Ignore our own broadcasts on the shared topic
        now = self.clock()
        name = msg.vehicle_name
        link = self.tracker.update(msg, now)
        if link is None:
            self.node.get_logger().warning(
                f"Drone link: {name or '<unnamed>'} sent an invalid DroneState, ignored",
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
        now = self.clock()
        for name in self.tracker.went_silent(now):
            self.node.get_logger().warning(
                f"Drone link: {name} silent for {self.tracker.timeout:.1f} s"
            )

    def log_links(self) -> None:
        """Logs how well each discovered drone was heard."""
        lines = self.tracker.summary()
        if not lines:
            self.node.get_logger().info("Drone link: no other drones heard")
            return
        for line in lines:
            self.node.get_logger().info(f"Drone link: {line}")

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
        return origin, p_now, self.clock()

    def predictions(self, dt: float, horizon: int, max_drones: int) -> list[DronePrediction] | None:
        """Other armed drones' predicted positions in our local NED for controller.step(drones=...)."""
        frame = self._frame()
        if frame is None:
            return None  # Can't place other drones in our frame: unknown, not "nobody"
        origin, p_now, now = frame
        lpos = self.vehicle.local_position  # _frame checked it, and it carries our GPS error
        own_error = (lpos.eph, lpos.epv)
        return self.tracker.predictions(now, origin, p_now, dt, horizon, max_drones, own_error)

    def has_origin(self) -> bool:
        """True once PX4 has a valid GPS origin to place other drones with."""
        lpos = self.vehicle.local_position
        return lpos is not None and bool(lpos.xy_global and lpos.z_global)

    def lost(self) -> list[str]:
        """Other drones that went silent while armed and airborne."""
        frame = self._frame()
        if frame is None:
            return []
        origin, _, now = frame
        return self.tracker.lost(now, origin, LOST_MIN_HEIGHT)

    def fresh_names(self) -> list[str]:
        """Other drones heard within the link timeout (armed or disarmed)."""
        return self.tracker.fresh_names(self.clock())
