"""Shares this drone's position on /<name>/shared/state and predicts the other drones' paths for the CBF."""

from __future__ import annotations

from typing import Any

import numpy as np
from iarc_interfaces.msg import DroneState
from rclpy.qos import QoSDurabilityPolicy, QoSHistoryPolicy, QoSProfile, QoSReliabilityPolicy

from iarc_flight.controllers.base import DronePrediction
from iarc_flight.runtime import per_node
from iarc_flight.runtime.drone_tracker import DroneTracker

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

        self.tracker = DroneTracker(timeout=0.5)  # s, a drone silent this long is ignored
        self.subs: dict[str, Any] = {}  # name -> subscription, one per drone we listen to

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
        self.tracker.update(msg, now)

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
