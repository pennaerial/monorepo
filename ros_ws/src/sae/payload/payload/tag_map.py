"""Shared tag geometry and camera axes for docking and delivery."""

import math
from pathlib import Path

import numpy as np
import yaml

# Camera optical frame (x right, y down, z forward) expressed in camera_link (x forward, z up).
CAMERA_LINK_FROM_OPTICAL = np.array(
    [
        [0.0, 0.0, 1.0],
        [-1.0, 0.0, 0.0],
        [0.0, -1.0, 0.0],
    ]
)


def quaternion_to_matrix(x: float, y: float, z: float, w: float) -> np.ndarray:
    """Rotation matrix for a (not necessarily normalized) quaternion."""
    norm = math.sqrt(x * x + y * y + z * z + w * w)
    if norm == 0.0:
        raise ValueError("zero-length quaternion")
    x, y, z, w = x / norm, y / norm, z / norm, w / norm
    return np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
        ]
    )


def upright_tag_rotation(yaw: float) -> np.ndarray:
    """World-from-tag rotation for an upright tag whose printed face points along `yaw`.

    The AprilTag library's tag frame has x to the right and y down as seen by someone facing
    the tag, and z pointing into the tag (away from that viewer).
    """
    c, s = math.cos(yaw), math.sin(yaw)
    x_axis = [-s, c, 0.0]  # viewer's right
    y_axis = [0.0, 0.0, -1.0]  # down
    z_axis = [-c, -s, 0.0]  # into the tag
    return np.column_stack([x_axis, y_axis, z_axis])


class TagPose:
    """Known world pose of one tag."""

    def __init__(self, position: np.ndarray, rotation: np.ndarray):
        self.position = position
        self.rotation = rotation


def load_tag_map(path: Path) -> tuple[str, float, dict[int, TagPose]]:
    """Reads the tag map YAML; returns (family, tag size in metres, poses by tag id)."""
    with open(path) as f:
        data = yaml.safe_load(f)

    family = str(data["family"])
    size_m = float(data["size_m"])
    tags: dict[int, TagPose] = {}
    for entry in data["tags"]:
        tag_id = int(entry["id"])
        if tag_id in tags:
            raise ValueError(f"tag id {tag_id} is listed twice in {path}")
        position = np.array([float(entry["x"]), float(entry["y"]), float(entry["z"])])
        rotation = (
            quaternion_to_matrix(*entry["orientation_xyzw"])
            if "orientation_xyzw" in entry
            else upright_tag_rotation(float(entry["yaw"]))
        )
        tags[tag_id] = TagPose(position, rotation)
    return family, size_m, tags
