"""Competition field coordinates and camera coverage shared by the survey planners."""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import TYPE_CHECKING

import numpy as np

if TYPE_CHECKING:
    from iarc_flight.minemap import FrameProjector

FIELD_X = (-12.192, 12.192)  # World ENU east range, m.
FIELD_Y = (5.0, 96.44)  # World ENU north range, m.

Cell = tuple[int, int]


@dataclass(frozen=True)
class FieldGrid:
    east: tuple[float, float] = FIELD_X
    north: tuple[float, float] = FIELD_Y
    cell: float = 0.6096  # 2 ft.
    origin_enu: tuple[float, float, float] = (0.0, 0.0, 0.0)  # World ENU location of NED origin.

    @property
    def width(self) -> int:
        return round((self.east[1] - self.east[0]) / self.cell)

    @property
    def height(self) -> int:
        return round((self.north[1] - self.north[0]) / self.cell)

    def cell_of_enu(self, east: float, north: float, clamp: bool = False) -> Cell | None:
        """The cell containing a world ENU point; None outside the field unless clamped."""
        col = math.floor((east - self.east[0]) / self.cell)
        row = self.height - 1 - math.floor((north - self.north[0]) / self.cell)
        if clamp:
            return min(max(col, 0), self.width - 1), min(max(row, 0), self.height - 1)
        if 0 <= col < self.width and 0 <= row < self.height:
            return col, row
        return None

    def centre_enu(self, cell: Cell) -> tuple[float, float]:
        """World ENU (east, north) of a cell's centre."""
        col, row = cell
        return (
            self.east[0] + (col + 0.5) * self.cell,
            self.north[0] + (self.height - 1 - row + 0.5) * self.cell,
        )

    def ned_to_enu(self, point) -> tuple[float, float]:
        """World ENU (east, north) of a local NED point."""
        return point[1] + self.origin_enu[0], point[0] + self.origin_enu[1]

    def cell_of_ned(self, point, clamp: bool = False) -> Cell | None:
        return self.cell_of_enu(*self.ned_to_enu(point), clamp=clamp)

    def centre_ned(self, cell: Cell) -> tuple[float, float]:
        """Local NED (north, east) of a cell's centre."""
        east, north = self.centre_enu(cell)
        return north - self.origin_enu[1], east - self.origin_enu[0]


def footprint_radii(
    altitude: float,
    horizontal_fov: float = 1.74,
    aspect: float = 0.75,
    cell: float = 0.6096,
    margin: float = 0.3,
    mount: float = 0.1,
) -> tuple[int, int]:
    """(sight, reach): footprint radii in cells across (east) and along (north) the lanes.

    For a level, north-facing downward camera (the x500_mono_cam_down defaults: 1.74 rad
    horizontal FOV, 1280 x 960). `margin` metres are kept free on each side for tracking error.
    """
    half_across = (altitude + mount) * math.tan(horizontal_fov / 2)
    radii = []
    for half in (half_across - margin, half_across * aspect - margin):
        radii.append(max(0, math.floor((2 * half / cell - 1) / 2)))
    return radii[0], radii[1]


class Coverage:
    """Count fully imaged field cells once per survey leg."""

    def __init__(self, grid: FieldGrid, inset: float = 0.0):
        self.grid = grid
        self.inset = inset
        self.looks = np.zeros((grid.height, grid.width), dtype=np.int32)
        self._counted = np.full((grid.height, grid.width), -1, dtype=np.int64)
        self.pass_id = 0
        self.frames = 0

    def begin_pass(self) -> int:
        """Start a new pass: cells may be counted again from here on."""
        self.pass_id += 1
        return self.pass_id

    def footprint(self, projector: FrameProjector) -> np.ndarray | None:
        """Ground corners in world ENU, or None if a corner ray misses the ground."""
        corners = projector.ground_footprint()
        if corners is None:
            return None
        return np.array([self.grid.ned_to_enu(point) for point in corners])

    def cells_inside(self, polygon: np.ndarray) -> np.ndarray:
        """bool [row, col]: cells wholly inside a convex ENU polygon, at least `inset` from its edges."""
        g = self.grid
        mask = np.zeros((g.height, g.width), dtype=bool)
        xs = g.east[0] + np.arange(g.width + 1) * g.cell
        ys = g.north[0] + np.arange(g.height + 1) * g.cell
        px, py = np.meshgrid(xs, ys)  # Corner (j, i): north index j, east index i.
        x0, y0, x1, y1 = (*polygon.min(axis=0), *polygon.max(axis=0))
        inside = (px >= x0) & (px <= x1) & (py >= y0) & (py <= y1)
        area = np.cross(polygon - polygon[0], np.roll(polygon, -1, axis=0) - polygon[0]).sum()
        if abs(area) < 1e-12:
            return mask
        sign = 1.0 if area > 0 else -1.0
        for a, b in zip(polygon, np.roll(polygon, -1, axis=0)):
            edge = b - a
            cross = edge[0] * (py - a[1]) - edge[1] * (px - a[0])
            inside &= sign * cross >= self.inset * np.hypot(*edge)
        cells = inside[:-1, :-1] & inside[:-1, 1:] & inside[1:, :-1] & inside[1:, 1:]
        mask[:] = cells[::-1]  # North index 0 is the start edge, which is the last row.
        return mask

    def observe(self, projector: FrameProjector) -> int:
        """Count the cells this frame read (once per pass); returns how many were new this pass."""
        polygon = self.footprint(projector)
        self.frames += 1
        if polygon is None:
            return 0
        new = self.cells_inside(polygon) & (self._counted != self.pass_id)
        self.looks[new] += 1
        self._counted[new] = self.pass_id
        return int(new.sum())
