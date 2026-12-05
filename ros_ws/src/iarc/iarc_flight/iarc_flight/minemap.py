"""Mine observations, frame projection, association and export; no simulator truth."""

from __future__ import annotations

import json
import math
import os
import tempfile
import time
from collections import deque
from dataclasses import asdict, dataclass
from pathlib import Path
from typing import TYPE_CHECKING

import numpy as np

if TYPE_CHECKING:
    from iarc_flight.survey_grid import Coverage, FieldGrid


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
        if not math.isfinite(detection.confidence) or not 0 <= detection.confidence <= 1:
            return None
        return self._project_pixel(detection.u, detection.v)

    def _project_pixel(self, u: float, v: float) -> np.ndarray | None:
        """Intersect a valid pixel ray with the configured flat NED ground plane."""
        if not (0 <= u < self.context.width and 0 <= v < self.context.height):
            return None
        ray = self.rays @ [u, v, 1.0]
        if not np.all(np.isfinite(ray)) or ray[2] <= 1e-8:
            return None
        distance = (self.ground_z - self.camera[2]) / ray[2]
        return self.camera + distance * ray if distance > 0 else None

    def ground_footprint(self) -> list[np.ndarray] | None:
        """Ground intersections of the four image corners in local NED."""
        u = self.context.width * (1 - 1e-9)
        v = self.context.height * (1 - 1e-9)
        corners = []
        for pixel in ((0, 0), (u, 0), (u, v), (0, v)):
            point = self._project_pixel(*pixel)
            if point is None:
                return None
            corners.append(point)
        return corners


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
        self.coverage: Coverage | None = None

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
            FrameProjector(context, self.camera_offset_frd, self.ground_z)
            if pending or self.coverage is not None
            else None
        )
        if self.coverage is not None:
            self.coverage.observe(projector)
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

    def mine_mask(
        self, grid: FieldGrid, margin: float = 0.0, min_observations: int = 1
    ) -> np.ndarray:
        """Mark each in-field mine cell and any cell centers within the given margin."""
        mask = np.zeros((grid.height, grid.width), dtype=bool)
        reach = math.ceil(margin / grid.cell) + 1 if margin > 0 else 0
        for mine in self.mines:
            if mine.observations < min_observations:
                continue
            east, north = grid.ned_to_enu(mine.position)
            cell = grid.cell_of_enu(east, north)
            if cell is None:
                continue
            col, row = cell
            mask[row, col] = True
            if not reach:
                continue
            for y in range(max(0, row - reach), min(grid.height, row + reach + 1)):
                for x in range(max(0, col - reach), min(grid.width, col + reach + 1)):
                    cell_east, cell_north = grid.centre_enu((x, y))
                    if math.hypot(cell_east - east, cell_north - north) <= margin:
                        mask[y, x] = True
        return mask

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
