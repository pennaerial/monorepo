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


def start_cell(width: int, height: int) -> tuple[int, int]:
    """The walker's start: the bottom-centre cell."""
    return width // 2, height - 1


def moves(eight: bool = False) -> list[tuple[int, int, float]]:
    """(dx, dy, cost) of every step the walker can take."""
    side = [(dx, dy, 1) for dx, dy in NEIGHBOURS]
    return side + ([(dx, dy, math.sqrt(2)) for dx, dy in DIAGONALS] if eight else [])


def distance_to_mines(blocked: np.ndarray, eight: bool = False) -> np.ndarray:
    """Each cell's distance to the nearest blocked cell or side wall (0 on blocked cells).

    Peels the free area one ring at a time: a cell survives a round if it and its side
    neighbours (all 8 with eight=True) did, with side walls blocked and top/bottom open.
    """
    free = ~blocked
    dist = free.astype(np.int32)
    height, width = free.shape
    offsets = (
        [(dy, dx) for dy in range(3) for dx in range(3)]
        if eight
        else ((1, 1), (0, 1), (2, 1), (1, 0), (1, 2))
    )
    k = 1
    while free.any():
        padded = np.pad(free, ((1, 1), (0, 0)), constant_values=True)
        padded = np.pad(padded, ((0, 0), (1, 1)), constant_values=False)
        survived = np.ones_like(free)
        for dy, dx in offsets:
            survived &= padded[dy : dy + height, dx : dx + width]
        free = survived
        k += 1
        dist[free] = k
    return dist


def connects(dist: np.ndarray, k: int, start, eight: bool = False) -> bool:
    """True if a walk from `start` to the top row exists through cells with dist >= k."""
    if dist[start[1], start[0]] < k:
        return False
    labels, _ = ndimage.label(dist >= k, structure=SQUARE if eight else None)
    return labels[start[1], start[0]] in labels[0]


def max_width(dist: np.ndarray, start, eight: bool = False) -> int:
    """The largest k for which a path gets through."""
    k = 0
    while connects(dist, k + 1, start, eight):
        k += 1
    return k


def shortest_path(dist: np.ndarray, k: int, start, eight: bool = False):
    """Shortest path from `start` to the top row through cells with dist >= k, or None.

    A* with the rows still to go as the heuristic. Returns cells from start to goal.
    """
    steps = moves(eight)
    height, width = dist.shape
    ok = (dist >= k).tolist()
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


def widest_path(dist: np.ndarray, start, eight: bool = False):
    """(clearance, path): the widest path and the shortest of those; (0, None) if none."""
    k = max_width(dist, start, eight)
    return (k, shortest_path(dist, k, start, eight)) if k else (0, None)


def band(path, k: int, width: int, height: int, eight: bool = False) -> set[tuple[int, int]]:
    """Every cell within k - 1 steps of the path: the cells that must be mine-free for width k."""
    h = k - 1
    cells = set()
    for x, y in path:
        for yy in range(max(0, y - h), min(height, y + h + 1)):
            reach = h if eight else h - abs(yy - y)
            for xx in range(max(0, x - reach), min(width, x + reach + 1)):
                cells.add((xx, yy))
    return cells
