"""Fixed initial survey policy. Coordinates here are local NED, metres."""

import numpy as np

from iarc_flight.trajectories.min_snap import Keyframe

# Competition arena in Gazebo ENU; kept independent of the simulation package.
FIELD_X = (-12.192, 12.192)
FIELD_Y = (5.0, 96.44)


def enu_to_ned(point, origin=(0.0, 0.0, 0.0)) -> np.ndarray:
    """Convert a world ENU point using the world ENU location of the NED origin."""
    east, north, up = np.asarray(point, dtype=float) - np.asarray(origin, dtype=float)
    return np.array([north, east, -up])


def survey_path(altitude: float = 3.0, origin=(0.0, 0.0, 0.0)) -> list[Keyframe]:
    """Seven alternating lanes, ending at rest, with fixed north yaw.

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
