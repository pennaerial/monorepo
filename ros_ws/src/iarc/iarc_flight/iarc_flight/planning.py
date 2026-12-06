"""Replaceable high-level search policy and route management, independent of ROS.

Replace plan_path() with a planner returning local-NED Keyframes.
SearchPlanner captures one fixed route and appends the return home.
"""

import math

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
    """Capture the complete survey route once, including the return home."""

    def __init__(self, altitude=4.0, origin=(0, 0, 0), mine_map=None):
        self.waypoints = plan_path(altitude, origin, mine_map)
        self.home = None

    def set_home(self, position) -> None:
        """Finalize the route at search entry, skipping consecutive coincident targets."""
        self.home = Keyframe(x=position[0], y=position[1], z=position[2], yaw=0, mode="scan")
        route, previous = [], np.asarray(position)
        for target in [*self.waypoints, self.home]:
            point = np.array([target.x, target.y, target.z])
            if np.linalg.norm(point - previous) > 1e-6:
                route.append(target)
                previous = point
        self.waypoints = route
