"""Path width ("clearance") on the cell grid.

A path has clearance k when every cell within k - 1 steps of every path cell is mine-free
(Manhattan distance, so mines grow as diamonds; Chebyshev with eight=True). Clearance 1 only
avoids the mine cells themselves. The field's left and right edges count as a wall of mines
just outside the field; the top and bottom edges do not. The walker starts at the
bottom-centre cell and reaching any cell of the top row (row 0) finishes the path.

Maps are numpy arrays indexed [y, x]; cells are (x, y) tuples. Neighbour and heap order
match BetterThanBous's clearance.py exactly, so ties resolve the same way.
"""

import heapq
import math

import numpy as np
from scipy import ndimage

NEIGHBOURS = ((1, 0), (-1, 0), (0, -1), (0, 1))
DIAGONALS = ((1, 1), (1, -1), (-1, 1), (-1, -1))
SQUARE = np.ones((3, 3), dtype=bool)
CROSS = ndimage.generate_binary_structure(2, 1)


def start_cell(width: int, height: int) -> tuple[int, int]:
    """The walker's start: the bottom-centre cell."""
    return width // 2, height - 1


def moves(eight: bool = False) -> list[tuple[int, int, float]]:
    """(dx, dy, cost) of every step the walker can take."""
    side = [(dx, dy, 1) for dx, dy in NEIGHBOURS]
    return side + ([(dx, dy, math.sqrt(2)) for dx, dy in DIAGONALS] if eight else [])


def distance_to_mines(blocked: np.ndarray, eight: bool = False) -> np.ndarray:
    """Distance to the nearest blocked cell or side wall (0 on blocked cells)."""
    free_with_walls = np.pad(~blocked, ((0, 0), (1, 1)), constant_values=False)
    metric = "chessboard" if eight else "taxicab"
    return ndimage.distance_transform_cdt(free_with_walls, metric=metric)[:, 1:-1]


def reachable_region(dist: np.ndarray, width: int, start, eight: bool = False) -> np.ndarray:
    """Cells reachable from the start while maintaining the requested clearance."""
    walkable = dist >= width
    x, y = start
    if not walkable[y, x]:
        return np.zeros_like(walkable)
    labels, _ = ndimage.label(walkable, structure=SQUARE if eight else CROSS)
    return labels == labels[y, x]


def widest_region(
    dist: np.ndarray, start, max_clearance: int, eight: bool = False
) -> tuple[int, np.ndarray | None]:
    """Highest allowed clearance that reaches the far edge, and its reachable region."""
    x, y = start
    upper = min(int(dist[y, x]), max_clearance)
    for width in range(upper, 0, -1):
        region = reachable_region(dist, width, start, eight)
        if region[0].any():
            return width, region
    return 0, None


def shortest_path(region: np.ndarray, start, eight: bool = False):
    """Shortest path from the start to the far edge through the given region, or None.

    A* with the rows still to go as the heuristic. Returns cells from start to goal.
    """
    steps = moves(eight)
    height, width = region.shape
    ok = region.tolist()
    if not ok[start[1]][start[0]]:
        return None
    best = {start: 0}
    came_from = {start: None}
    frontier = [(start[1], 0, start)]
    while frontier:
        _, cost, cell = heapq.heappop(frontier)
        if cost > best[cell]:
            continue
        if cell[1] == 0:
            path = []
            while cell is not None:
                path.append(cell)
                cell = came_from[cell]
            return path[::-1]
        for dx, dy, step in steps:
            x, y = cell[0] + dx, cell[1] + dy
            new = cost + step
            if (
                0 <= x < width
                and 0 <= y < height
                and ok[y][x]
                and new < best.get((x, y), float("inf")) - 1e-9
            ):
                best[(x, y)] = new
                came_from[(x, y)] = cell
                heapq.heappush(frontier, (new + y, new, (x, y)))
    return None


def clearance_band(region: np.ndarray, width: int, eight: bool = False) -> np.ndarray:
    """Include all in-grid cells within width - 1 steps of the given cells."""
    if width <= 1:
        return region
    return ndimage.binary_dilation(
        region, structure=SQUARE if eight else CROSS, iterations=width - 1
    )
