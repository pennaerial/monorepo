"""Replaceable high-level search policy and route management, independent of ROS.

Replace plan_path() with the team's planner; return local-NED Keyframes. Route
replacement and return-home handling live in SearchPlanner, not in the flight mode.
"""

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


def plan_path(altitude: float = 3.0, origin=(0.0, 0.0, 0.0), mine_map=None) -> list[Keyframe]:
    """Seven alternating lanes, ending at rest, with fixed north yaw.

    Placeholder policy: replace this function with the new planning algorithm.
    mine_map is available for future planning; the placeholder does not use it.
    The 3 m survey altitude and downward X500 camera give nominal overlapping
    footprints across the whole field. No mine ground truth is used here.
    """
    width = FIELD_X[1] - FIELD_X[0]
    # Centre one scan lane in each of seven equal-width strips.
    lanes = FIELD_X[0] + (np.arange(7) + 0.5) * width / 7
    near, far = FIELD_Y[0] + 2.0, FIELD_Y[1] - 2.0
    targets = []
    for i, east in enumerate(lanes):
        # Alternate north/south travel while keeping the camera's yaw fixed.
        for north in (near, far) if i % 2 == 0 else (far, near):
            p = enu_to_ned((east, north, origin[2] + altitude), origin)
            targets.append(Keyframe(x=p[0], y=p[1], z=p[2], yaw=0.0, mode="scan"))
    return targets


class SearchPlanner:
    """Own remaining targets, deferred replacements, and automatic return home."""

    def __init__(self, altitude=3.0, origin=(0, 0, 0), mine_map=None, tolerance=0.3, ground_z=0):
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
