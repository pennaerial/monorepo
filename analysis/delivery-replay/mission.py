"""Level touchdown geometry and elapsed-time accounting for the 2027 DLZ study."""

import math
from functools import lru_cache
from pathlib import Path
from xml.etree import ElementTree as ET

import numpy as np

MODEL = Path(__file__).resolve().parents[2] / "gz-models/models/advanced_aircraft"
MISSION_S = 240
UNLOAD_S = 60
BONUS_LIMITS_S = (120, 180)


@lru_cache(maxsize=1)
def supports():
    """Project near-ground frame vertices through the collision mesh's SDF transform."""
    collision = ET.parse(MODEL / "model.sdf").find(".//collision[@name='airframe_collision']")
    mesh = collision.find("geometry/mesh")
    scale = np.fromstring(mesh.findtext("scale"), sep=" ")
    translation_x, translation_y, height, roll, pitch, yaw = np.fromstring(
        collision.findtext("pose"), sep=" "
    )
    if not np.allclose([roll, pitch, yaw], [-math.pi / 2, 0, math.pi / 2]):
        raise ValueError("Update the frame rotation for this SDF")
    file = MODEL / "meshes" / Path(mesh.findtext("uri")).name
    triangles = np.fromfile(file, dtype="(3,)<f4,(3,3)<f4,<u2", offset=84)
    x, y, z = (triangles["f1"].reshape(-1, 3) * scale).T
    above_ground = height - y
    if abs(above_ground.min()) > 0.001:
        raise ValueError("Frame is not on the modeled ground")
    low = above_ground <= above_ground.min() + 0.0001
    return np.unique(np.column_stack((translation_x - z[low], translation_y + x[low])), axis=0)


def support_gap(survey, center, yaw):
    """Signed clearance in metres. A negative value puts a support outside the pad."""
    c, s = math.cos(yaw), math.sin(yaw)
    xy = supports() @ [[c, s], [-s, c]] + center
    return float(np.min(((xy[:, None, :] - survey.corners) * survey.normals).sum(axis=2)))


def time_budget(rover_s, *, flight_s=None, other_s=None):
    """Account for measured parts only. Missing times cannot produce a mission result."""
    values = [v for v in (rover_s, flight_s, other_s) if v is not None]
    if any(not math.isfinite(v) or v < 0 for v in values):
        raise ValueError("Durations must be finite and non-negative")
    total = math.fsum(values)
    return dict(
        measured_s=round(total, 3),
        remaining_s={str(n): round(n - total, 3) for n in (*BONUS_LIMITS_S, MISSION_S)},
        all_times_supplied=len(values) == 3,
    )
