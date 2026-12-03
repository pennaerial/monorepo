"""Detector boundary and a local mine map; no Gazebo ground truth dependency."""

import json
import math
import os
import tempfile
from dataclasses import asdict, dataclass
from pathlib import Path

import numpy as np


@dataclass(frozen=True)
class PixelDetection:
    u: float
    v: float
    confidence: float


@dataclass(frozen=True)
class FrameContext:
    stamp: float
    position: tuple[float, float, float]  # Local NED, latest received telemetry.
    attitude: tuple[float, float, float, float]  # PX4 wxyz: FRD body -> NED.
    k: tuple[float, ...]  # Rectilinear CameraInfo K, row-major.
    width: int
    height: int


class PlaceholderDetector:
    name = "placeholder"
    available = False

    def detect(self, image, context: FrameContext) -> list[PixelDetection]:
        """TODO: replace with image-based PFM-1 detection; return pixel centres."""
        return []


def body_to_ned(quaternion) -> np.ndarray:
    """Normalize a wxyz attitude quaternion and return its body-to-NED rotation."""
    q = np.asarray(quaternion, dtype=float)
    if not np.all(np.isfinite(q)) or np.linalg.norm(q) < 1e-9:
        raise ValueError("Invalid body attitude")
    w, x, y, z = q / np.linalg.norm(q)
    return np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
        ]
    )


def project_detection(
    detection: PixelDetection,
    context: FrameContext,
    camera_offset_frd=(0.0, 0.0, -0.1),
    ground_z: float = 0.0,
) -> np.ndarray | None:
    """Intersect a downward-X500 optical ray with a flat local-NED ground plane.

    Optical right/down/forward map to body right/back/down. Mount offset is
    body FRD; the SDF's camera is 0.1 m above the X500 body origin.
    """
    if not (0 <= detection.u < context.width and 0 <= detection.v < context.height):
        return None
    if not math.isfinite(detection.confidence) or not 0 <= detection.confidence <= 1:
        return None
    k = np.asarray(context.k).reshape(3, 3)
    if not np.all(np.isfinite(k)) or k[0, 0] <= 0 or k[1, 1] <= 0:
        return None
    try:
        rotation = body_to_ned(context.attitude)
        ray_optical = np.linalg.solve(k, [detection.u, detection.v, 1.0])
    except (ValueError, np.linalg.LinAlgError):
        return None
    optical_to_body = np.array([[0, -1, 0], [1, 0, 0], [0, 0, 1]])
    # Rotate both the viewing ray and camera offset into the vehicle's local map frame.
    ray = rotation @ optical_to_body @ ray_optical
    camera = np.asarray(context.position) + rotation @ np.asarray(camera_offset_frd)
    if not np.all(np.isfinite(camera)) or not np.all(np.isfinite(ray)) or ray[2] <= 1e-8:
        return None
    distance = (ground_z - camera[2]) / ray[2]
    if distance <= 0:
        return None
    return camera + distance * ray


@dataclass
class MineEstimate:
    id: int
    position: list[float]
    confidence: float
    observations: int
    first_seen: float
    last_seen: float


class MineMap:
    def __init__(self, association_radius: float = 0.1):
        """Create an empty local map with a horizontal observation-matching radius."""
        self.association_radius = association_radius
        self.mines: list[MineEstimate] = []

    def observe(self, point, confidence: float, stamp: float) -> None:
        """Merge a valid observation into a nearby estimate, or create a new mine ID."""
        point = np.asarray(point, dtype=float)
        if (
            point.shape != (3,)
            or not np.all(np.isfinite(point))
            or not math.isfinite(confidence)
            or not 0 <= confidence <= 1
            or not math.isfinite(stamp)
        ):
            return
        distances = [np.linalg.norm(point[:2] - np.array(m.position[:2])) for m in self.mines]
        if distances and min(distances) <= self.association_radius:
            mine = self.mines[int(np.argmin(distances))]
            n = mine.observations
            # Running means give each observation equal weight.
            mine.position = ((np.asarray(mine.position) * n + point) / (n + 1)).tolist()
            mine.confidence = (mine.confidence * n + confidence) / (n + 1)
            mine.observations += 1
            mine.first_seen = min(mine.first_seen, stamp)
            mine.last_seen = max(mine.last_seen, stamp)
        else:
            self.mines.append(
                MineEstimate(len(self.mines), point.tolist(), confidence, 1, stamp, stamp)
            )

    def save(self, path: Path, metadata: dict) -> None:
        """Atomic snapshot; callers log I/O failures without stopping flight."""
        payload = {**metadata, "frame": "local_ned", "mines": [asdict(m) for m in self.mines]}
        path.parent.mkdir(parents=True, exist_ok=True)
        temporary = None
        try:
            with tempfile.NamedTemporaryFile(mode="w", dir=path.parent, delete=False) as stream:
                temporary = stream.name
                json.dump(payload, stream, indent=2, allow_nan=False)
                stream.write("\n")
            os.replace(temporary, path)
        finally:
            if temporary is not None and os.path.exists(temporary):
                os.unlink(temporary)
