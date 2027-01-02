"""Detects RC pilot takeover (leaving OFFBOARD) and holds position if the pilot flips back."""

from __future__ import annotations

from collections.abc import Callable
from typing import Any

import numpy as np
from px4_msgs.msg import VehicleStatus


class PilotTakeover:
    """Suspends a mode once the drone leaves OFFBOARD after having been in OFFBOARD.

    While suspended:
    - Outside OFFBOARD: publishes nothing so PX4's pilot mode owns setpoints.
    - Back in OFFBOARD: captures (position, yaw) once and publishes a stationary hold every tick.
      UAVModeManager still sends the OFFBOARD heartbeat while the mode is active, so going silent
      would let PX4 keep the last POSCTL stick velocity setpoint indefinitely.
    """

    def __init__(self, vehicle: Any) -> None:
        self.vehicle = vehicle
        self.active = False
        self._seen_offboard = False
        self._hold: tuple[np.ndarray, float] | None = None

    def reset(self) -> None:
        """Reset state on mode entry, capturing whether PX4 is already in OFFBOARD."""
        self.active = False
        self._seen_offboard = self.vehicle.nav_state == VehicleStatus.NAVIGATION_STATE_OFFBOARD
        self._hold = None

    def check(self, on_takeover: Callable[[], None] | None = None) -> bool:
        """Return True if the mode is suspended (publishing a stationary hold if back in OFFBOARD)."""
        offboard = self.vehicle.nav_state == VehicleStatus.NAVIGATION_STATE_OFFBOARD
        if self.active:
            if offboard:
                pos = self.vehicle.local_position
                if pos is not None:
                    if self._hold is None:
                        yaw = self.vehicle.yaw if self.vehicle.yaw is not None else pos.heading
                        self._hold = (np.array([pos.x, pos.y, pos.z]), yaw)
                    hold, hold_yaw = self._hold
                    self.vehicle.publish_trajectory_setpoint(
                        hold, np.zeros(3), np.zeros(3), hold_yaw
                    )
            else:
                self._hold = None
            return True
        if offboard:
            self._seen_offboard = True
            return False
        if self._seen_offboard:
            self.active = True
            if on_takeover is not None:
                on_takeover()
            return True
        return False
