"""Which cells the camera has read, and known mines as cells.

A frame reads every cell lying wholly inside its ground footprint (shrunk by `inset` metres
for position error). A cell counts at most once per pass, so `looks` holds clean readings
from distinct passes, the quantity the solver's passes_needed refers to. The caller starts
a pass with begin_pass(); the search planner starts one per leg.

Mines live in MineMap as metric estimates; mine_cells() turns them into the solver's cells.
With 2 ft cells and the path on cell centres, avoiding a mine's own cell keeps the path
centre at least 1 ft from the mine (the rules' radius), so the default margin is 0.
"""

import math

import numpy as np

from iarc_flight.minemap import FrameContext, FrameProjector, PixelDetection
from iarc_flight.prunesweep.field import FieldGrid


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
    def __init__(
        self,
        grid: FieldGrid,
        camera_offset_frd=(0.0, 0.0, -0.1),
        ground_z: float = 0.0,
        inset: float = 0.0,
    ):
        self.grid, self.camera_offset_frd, self.ground_z, self.inset = (
            grid,
            camera_offset_frd,
            ground_z,
            inset,
        )
        self.looks = np.zeros((grid.height, grid.width), dtype=np.int32)
        self._counted = np.full((grid.height, grid.width), -1, dtype=np.int64)
        self.pass_id = 0
        self.frames = 0

    def begin_pass(self) -> int:
        """Start a new pass: cells may be counted again from here on."""
        self.pass_id += 1
        return self.pass_id

    def footprint(self, context: FrameContext) -> np.ndarray | None:
        """(4, 2) ENU (east, north) ground corners of the image, or None if any misses the ground."""
        projector = FrameProjector(context, self.camera_offset_frd, self.ground_z)
        u, v = context.width * (1 - 1e-9), context.height * (1 - 1e-9)
        corners = []
        for pu, pv in ((0, 0), (u, 0), (u, v), (0, v)):
            point = projector.project(PixelDetection(pu, pv, 1.0))
            if point is None:
                return None
            corners.append(self.grid.ned_to_enu(point))
        return np.array(corners)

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

    def observe(self, context: FrameContext) -> int:
        """Count the cells this frame read (once per pass); returns how many were new this pass."""
        polygon = self.footprint(context)
        self.frames += 1
        if polygon is None:
            return 0
        new = self.cells_inside(polygon) & (self._counted != self.pass_id)
        self.looks[new] += 1
        self._counted[new] = self.pass_id
        return int(new.sum())


def mine_cells(mines, grid: FieldGrid, margin: float = 0.0, min_observations: int = 1):
    """bool [row, col]: cells holding a mine estimate, plus cells whose centre is within
    `margin` metres of one. Estimates outside the field are ignored."""
    mask = np.zeros((grid.height, grid.width), dtype=bool)
    reach = math.ceil(margin / grid.cell) + 1 if margin > 0 else 0
    for mine in mines:
        if mine.observations < min_observations:
            continue
        east, north = grid.ned_to_enu(mine.position)
        cell = grid.cell_of_enu(east, north)
        if cell is None:
            continue
        mask[cell[1], cell[0]] = True
        for dy in range(-reach, reach + 1):
            for dx in range(-reach, reach + 1):
                c = (cell[0] + dx, cell[1] + dy)
                if 0 <= c[0] < grid.width and 0 <= c[1] < grid.height:
                    ce, cn = grid.centre_enu(c)
                    if math.hypot(ce - east, cn - north) <= margin:
                        mask[c[1], c[0]] = True
    return mask
