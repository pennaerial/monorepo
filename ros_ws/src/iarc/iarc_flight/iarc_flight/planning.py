"""Replaceable high-level search policy and route management, independent of ROS.

Replace plan_path() with the team's planner; return local-NED Keyframes. Route
replacement and return-home handling live in SearchPlanner, not in the flight mode.
"""

import math
from collections import deque

import numpy as np

from iarc_flight.trajectories.min_snap import Keyframe

# Competition arena in Gazebo ENU; kept independent of the simulation package.
FIELD_X = (-12.192, 12.192)
FIELD_Y = (5.0, 96.44)


def enu_to_ned(point, origin=(0.0, 0.0, 0.0)) -> np.ndarray:
    """Convert a world ENU point using the world ENU location of the NED origin."""
    east, north, up = np.asarray(point, dtype=float) - np.asarray(origin, dtype=float)
    return np.array([north, east, -up])


def plan_path(altitude: float = 4.0, origin=(0.0, 0.0, 0.0), mine_map=None) -> list[Keyframe]:
    """Cover the field with overlapping camera footprints and fixed north yaw.

    Geometry matches mono_cam/model.sdf (1.74 rad horizontal FOV, 1280x960).
    Reserve 25% of the footprint for attitude/tracking error and clipped mines.
    Four lanes at 4 m keep a 120x66 mm mine roughly 16x9 pixels at nadir.
    mine_map is available for adaptive policies; no mine ground truth is used.
    """
    if not math.isfinite(altitude) or altitude <= 0:
        raise ValueError("Survey altitude must be finite and positive")
    width = FIELD_X[1] - FIELD_X[0]
    footprint = 2 * altitude * math.tan(1.74 / 2)
    usable_width = footprint * 0.75
    lane_count = math.ceil(width / usable_width)
    lanes = FIELD_X[0] + (np.arange(lane_count) + 0.5) * width / lane_count
    inset = min(2.0, usable_width * (960 / 1280) / 2)
    near, far = FIELD_Y[0] + inset, FIELD_Y[1] - inset
    targets = []
    for i, east in enumerate(lanes):
        # Alternate north/south travel while keeping the camera's yaw fixed.
        for north in (near, far) if i % 2 == 0 else (far, near):
            p = enu_to_ned((east, north, origin[2] + altitude), origin)
            targets.append(Keyframe(x=p[0], y=p[1], z=p[2], yaw=0.0, mode="scan"))
    return targets


class SearchPlanner:
    """Own remaining targets, deferred replacements, and automatic return home."""

    def __init__(self, altitude=4.0, origin=(0, 0, 0), mine_map=None, tolerance=0.3, ground_z=0):
        """Call the replaceable policy once and initialize a fresh route."""
        self.mine_map = mine_map  # Live map reference for future adaptive planning.
        self._queue = deque(plan_path(altitude, origin, mine_map))
        self.pending_path = None
        self.home = None
        self.returning = self.complete = False
        self.tolerance, self.ground_z = tolerance, ground_z

    def set_home(self, position) -> None:
        """Capture the measured post-takeoff position as the final return target."""
        self.home = Keyframe(x=position[0], y=position[1], z=position[2], yaw=0, mode="scan")

    def replace_path(self, waypoints: list[Keyframe]) -> None:
        """Validate a replacement; the latest request wins at the next stopped waypoint."""
        validated = [Keyframe.model_validate(k).model_copy(deep=True) for k in waypoints]
        if any(
            not np.all(np.isfinite([k.x, k.y, k.z, k.yaw])) or k.z >= self.ground_z
            for k in validated
        ):
            raise ValueError("Replacement targets must be finite and above the NED ground plane")
        self.pending_path = validated

    def next_target(self, position) -> Keyframe | None:
        """Select the next target at a stop, or report completion after returning home."""
        if self.home is None:
            raise RuntimeError("Set home before requesting a flight target")
        if self.pending_path is not None:
            self._queue, self.pending_path = deque(self.pending_path), None
            self.returning = self.complete = False
        while True:
            if not self._queue:
                if self.returning:
                    self.complete = True
                    return None
                self.returning = True
                self._queue.append(self.home)
            target = self._queue.popleft()
            if (
                np.linalg.norm(np.asarray(position) - [target.x, target.y, target.z])
                >= self.tolerance
            ):
                return target
