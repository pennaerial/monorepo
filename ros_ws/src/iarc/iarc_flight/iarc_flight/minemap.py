"""Mine observations, frame projection, association and export; no simulator truth."""

import json
import math
import os
import tempfile
import time
from collections import deque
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
    position: tuple[float, float, float]  # Local NED, interpolated at image exposure time.
    attitude: tuple[float, float, float, float]  # PX4 wxyz: FRD body -> NED.
    k: tuple[float, ...]  # Rectilinear CameraInfo K, row-major.
    width: int
    height: int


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
    try:
        return FrameProjector(context, camera_offset_frd, ground_z).project(detection)
    except (ValueError, np.linalg.LinAlgError):
        return None


class FrameProjector:
    """Cache camera geometry once for all detections belonging to one image."""

    def __init__(self, context, camera_offset_frd=(0, 0, -0.1), ground_z=0.0):
        """Prepare the optical-to-NED transform and camera position at exposure."""
        k = np.asarray(context.k, dtype=float).reshape(3, 3)
        if not np.all(np.isfinite(k)) or k[0, 0] <= 0 or k[1, 1] <= 0:
            raise ValueError("Invalid camera intrinsics")
        rotation = body_to_ned(context.attitude)
        optical_to_body = np.array([[0, -1, 0], [1, 0, 0], [0, 0, 1]])
        self.rays = rotation @ optical_to_body @ np.linalg.inv(k)
        self.camera = np.asarray(context.position) + rotation @ np.asarray(camera_offset_frd)
        self.context, self.ground_z = context, ground_z
        if not np.all(np.isfinite(self.camera)) or not math.isfinite(ground_z):
            raise ValueError("Invalid camera position or ground plane")

    def project(self, detection: PixelDetection) -> np.ndarray | None:
        """Intersect a valid pixel ray with the configured flat NED ground plane."""
        if not (0 <= detection.u < self.context.width and 0 <= detection.v < self.context.height):
            return None
        if not math.isfinite(detection.confidence) or not 0 <= detection.confidence <= 1:
            return None
        ray = self.rays @ [detection.u, detection.v, 1.0]
        if not np.all(np.isfinite(ray)) or ray[2] <= 1e-8:
            return None
        distance = (self.ground_z - self.camera[2]) / ray[2]
        return self.camera + distance * ray if distance > 0 else None


@dataclass
class MineEstimate:
    id: int
    position: list[float]
    confidence: float
    observations: int
    first_seen: float
    last_seen: float


class MineMap:
    # TODO: add tentative/confirmed mines and uncertainty-aware observation association.
    # Do this after pose synchronization is validated with a real image detector.

    def __init__(self, association_radius=0.1, camera_offset_frd=(0, 0, -0.1), ground_z=0.0):
        """Create an empty local map with a horizontal observation-matching radius."""
        self.association_radius = association_radius
        self.mines: list[MineEstimate] = []
        self.camera_offset_frd, self.ground_z = camera_offset_frd, ground_z
        self._pending = deque()
        self._projector = None
        self.coverage = None  # Optional prunesweep.Coverage, told about every detected frame.

    @property
    def pending(self) -> bool:
        """Report whether a detected frame still has observations awaiting fusion."""
        return bool(self._pending)

    def start_frame(self, context: FrameContext, detections) -> None:
        """Prepare one bounded detector result for incremental map updates."""
        if self.pending:
            raise RuntimeError("Finish the current map frame before starting another")
        pending = deque(detections)
        projector = (
            FrameProjector(context, self.camera_offset_frd, self.ground_z) if pending else None
        )
        if self.coverage is not None:
            # Every detected frame read its footprint, including frames with no detections.
            self.coverage.observe(context)
        self._projector, self._pending = projector, pending

    def update(self, max_detections=32, time_budget=0.002) -> int:
        """Project and fuse a small batch, keeping map work off the flight deadline."""
        deadline, processed = time.monotonic() + time_budget, 0
        while self._pending and processed < max_detections and time.monotonic() < deadline:
            detection = self._pending.popleft()
            point = self._projector.project(detection)
            if point is not None:
                self.observe(point, detection.confidence, self._projector.context.stamp)
            processed += 1
        return processed

    def discard_pending(self) -> None:
        """Drop unfinished fusion during shutdown without altering saved estimates."""
        self._pending.clear()
        self._projector = None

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
