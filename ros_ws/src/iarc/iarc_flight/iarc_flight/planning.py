"""Replaceable high-level search policy, independent of ROS.

Replace plan_path() with a planner returning the complete local-NED survey route.
"""

import math

import numpy as np

from iarc_flight.trajectories.min_snap import Keyframe

# Competition arena in Gazebo ENU; kept independent of the simulation package.
FIELD_X = (-12.192, 12.192)
FIELD_Y = (5.0, 96.44)
MAX_WAYPOINT_SPACING = 5.0


def enu_to_ned(point, origin=(0.0, 0.0, 0.0)) -> np.ndarray:
    """Convert a world ENU point using the world ENU location of the NED origin."""
    east, north, up = np.asarray(point, dtype=float) - np.asarray(origin, dtype=float)
    return np.array([north, east, -up])


def plan_path(altitude: float = 4.0, origin=(0.0, 0.0, 0.0), mine_map=None) -> list[Keyframe]:
    """Cover the field using the boustrophedon mission's evenly spaced lane pattern.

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
    # Use a multiple of three intervals to retain the reference mission's thirds.
    intervals = 3 * max(1, math.ceil((far - near) / (3 * MAX_WAYPOINT_SPACING)))
    targets = []
    for i, east in enumerate(lanes):
        norths = np.linspace(near, far, intervals + 1)
        if i % 2:
            norths = norths[::-1]
        for j, north in enumerate(norths):
            yaw = 0.0 if i % 2 == 0 else math.pi
            if j == intervals and i < lane_count - 1:
                yaw = math.pi / 2  # Face east before moving across to the next lane.
            p = enu_to_ned((east, north, origin[2] + altitude), origin)
            targets.append(
                Keyframe(x=p[0], y=p[1], z=p[2], yaw=yaw, mode="move" if j == 0 else "scan")
            )
        if i < lane_count - 1:
            # Keep cross-lane moves within the same waypoint-spacing limit.
            steps = math.ceil((lanes[i + 1] - east) / MAX_WAYPOINT_SPACING)
            for crossing_east in np.linspace(east, lanes[i + 1], steps + 1)[1:-1]:
                p = enu_to_ned((crossing_east, norths[-1], origin[2] + altitude), origin)
                targets.append(Keyframe(x=p[0], y=p[1], z=p[2], yaw=math.pi / 2, mode="move"))
    return targets
