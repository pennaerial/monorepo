"""PruneSweep: boustrophedon lanes that skip every cell that can no longer change the answer.

Ported from BetterThanBous (prunesweep.py at 90d93b3, with its BEST_SETTINGS as defaults).
The planner proves the widest walkable path from the bottom-centre cell to the top row:

- The optimistic map counts unread cells as free, so its widest path (U, capped at
  max_clearance) is an upper bound on the true width.
- The pessimistic map counts every cell short of passes_needed clean readings as a mine,
  so any path on it is safe at its width. When it connects at U, the answer is proven.
- Let S be the cells joined to the start at level U on the optimistic map. Only an unread
  cell within U - 1 of S can still move either bound, so every other cell is never flown.

Drones fly lanes 2 * sight + 1 cells apart, cut down to runs of relevant rows (split where
more than `gap` rows in a row are irrelevant). An idle drone takes the nearest unclaimed
run, with `group_penalty` cells added for runs outside its own contiguous lane group.

The solver is pure: callers own motion and sensing. Each call to `plan()` takes drone
cells and returns the job of every busy drone; `looks` (clean readings per cell, at most
one per pass) and `mines` (known mine cells) are public arrays the caller keeps current.
"""

from dataclasses import dataclass
from typing import Literal

import numpy as np
from scipy import ndimage

from iarc_flight.prunesweep import clearance

Cell = tuple[int, int]
CROSS = ndimage.generate_binary_structure(2, 1)
SQUARE = np.ones((3, 3), dtype=bool)


@dataclass(frozen=True)
class PruneSweepConfig:
    """Grid, sensing and policy settings; defaults are BetterThanBous's BEST_SETTINGS."""

    width: int = 40
    height: int = 150
    sight: int = 1  # Footprint radius across the lanes, in cells; lanes are 2 * sight + 1 apart.
    reach: int | None = None  # Footprint radius along the lanes; None: same as sight.
    passes_needed: int = 1  # Clean readings (one per pass) a cell needs to count as clear.
    scan_slow: float = 1  # Cost of a scanning cell relative to a transit cell.
    eight_way: bool = False  # Diagonal walking and Chebyshev clearance.
    max_clearance: int = 5  # Widest clearance aimed for.
    focus: Literal["none", "path", "auto"] = "auto"
    cover: Literal["near", "band", "auto"] = "near"
    passes: Literal["band", "all"] = "band"
    assign: Literal["groups", "rate"] = "groups"
    overlap: bool = True
    group_penalty: float = 20  # Cells charged for a run outside the drone's own lane group.
    gap: int = 3  # Irrelevant rows in a row that split a lane into two runs.
    cost_switch: float = (
        4  # cover "auto": passes_needed x scan_slow at which only the band is flown.
    )
    stall: int | None = (
        12  # plan() calls at one cell before a busy drone drops its job; None: never.
    )

    @property
    def along(self) -> int:
        return self.sight if self.reach is None else self.reach


@dataclass
class Job:
    """A lane run: fly to `entry`, then scan along the lane to `end`."""

    lane: int
    entry: Cell
    end: Cell
    scan: bool = False  # True once the drone has reached `entry`.
    id: int = 0  # Unique per job; a new id means a new pass.

    def target(self) -> Cell:
        return self.end if self.scan else self.entry


class PruneSweep:
    def __init__(self, config: PruneSweepConfig, positions: dict[int, Cell]):
        """Build the lanes and split them into one contiguous group per drone."""
        self.config = config
        self.looks = np.zeros((config.height, config.width), dtype=np.int32)
        self.mines = np.zeros((config.height, config.width), dtype=bool)
        self.start = clearance.start_cell(config.width, config.height)
        self.jobs: dict[int, Job] = {}
        self.stall: dict[int, tuple[Cell, int]] = {}
        self.candidate = None  # (U, on the 1-pass pessimistic map, path) held between calls.
        self.path: list[Cell] = []  # Path currently aimed at.
        self.path_width = 0
        self.work = None  # bool [y, x]: cells still worth reading.
        self.done = False
        self.result = None  # {"width", "path"} once proven.
        self._positions: dict[int, Cell] = dict(positions)
        self._next_id = 0
        self._build_lanes()

    # ---------------- Maps and proof

    def _optimistic(self) -> np.ndarray:
        return clearance.distance_to_mines(self.mines, self.config.eight_way)

    def _pessimistic(self, passes: int | None = None) -> np.ndarray:
        passes = self.config.passes_needed if passes is None else passes
        blocked = self.mines | (self.looks < passes)
        blocked[self.start[1], self.start[0]] = False  # The walker stands there.
        return clearance.distance_to_mines(blocked, self.config.eight_way)

    def _capped(self, k: int) -> int:
        return min(k, self.config.max_clearance)

    def check_proven(self) -> bool:
        """Declare the answer if the optimistic and pessimistic widths meet."""
        eight = self.config.eight_way
        upper = self._capped(clearance.max_width(self._optimistic(), self.start, eight))
        pessimistic = self._pessimistic()
        if upper == 0 or clearance.connects(pessimistic, upper, self.start, eight):
            path = clearance.shortest_path(pessimistic, upper, self.start, eight) if upper else None
            self.done = True
            self.result = {"width": upper if path else 0, "path": path}
            self.path, self.path_width = path or [], upper
            return True
        return False

    def anytime_answer(self) -> dict:
        """Best answer so far: the widest path on the pessimistic map (proven or not)."""
        if self.done:
            return {**self.result, "proven": True}
        eight = self.config.eight_way
        pessimistic = self._pessimistic()
        k = self._capped(clearance.max_width(pessimistic, self.start, eight))
        path = clearance.shortest_path(pessimistic, k, self.start, eight) if k else None
        return {"width": k if path else 0, "path": path, "proven": False}

    # ---------------- Lanes

    def _build_lanes(self) -> None:
        width, r = self.config.width, self.config.sight
        pitch = 2 * r + 1
        self.centres = sorted({min(cx, width - 1 - r) for cx in range(r, width + r, pitch)})
        self.lane_cols = {c: [] for c in self.centres}
        for col in range(width):
            self.lane_cols[min(self.centres, key=lambda c: (abs(c - col), c))].append(col)
        n = len(self._positions)
        self.group_of = {}
        order = sorted(self._positions, key=lambda i: self._positions[i][0])
        for k, index in enumerate(order):
            for c in self.centres[k * len(self.centres) // n : (k + 1) * len(self.centres) // n]:
                self.group_of[c] = index

    # ---------------- What is still worth reading

    def _band_mask(self, path, k: int, keep) -> np.ndarray:
        mask = np.zeros_like(self.mines)
        c = self.config
        for x, y in clearance.band(path, k, c.width, c.height, c.eight_way):
            if keep(x, y):
                mask[y, x] = True
        return mask

    def compute_work(self) -> list[np.ndarray]:
        """Masks of cells still worth reading, highest priority first."""
        c = self.config
        eight = c.eight_way
        optimistic = self._optimistic()
        U = self._capped(clearance.max_width(optimistic, self.start, eight))
        mines, looks = self.mines, self.looks
        labels, _ = ndimage.label(optimistic >= U, structure=SQUARE if eight else None)
        S = labels == labels[self.start[1], self.start[0]]
        near = (
            ndimage.binary_dilation(S, structure=SQUARE if eight else CROSS, iterations=U - 1)
            if U > 1
            else S
        )
        P = c.passes_needed
        first = 1 if (c.passes == "band" and P > 1) else P
        tier1 = near & ~mines & (looks < first)
        tier2 = np.zeros_like(tier1)
        if first < P and (c.overlap or not tier1.any()):
            path = self._candidate_path(U, optimistic)
            if path:
                tier2 = self._band_mask(
                    path, U, lambda x, y: not mines[y, x] and first <= looks[y, x] < P
                )
        self.path_width = U

        def focus_mask():
            path = self._candidate_path(U, optimistic)
            if not path:
                return np.zeros_like(tier1)
            return self._band_mask(path, U, lambda x, y: not mines[y, x] and looks[y, x] < P)

        band_only = c.cover == "band" or (
            c.cover == "auto" and P * max(1, c.scan_slow) >= c.cost_switch
        )
        if band_only:
            return [focus_mask()]
        tiers = [tier1, tier2]
        if c.focus == "path" or (c.focus == "auto" and P > 1):
            tiers.insert(0, focus_mask())
        return tiers

    def _candidate_path(self, U: int, optimistic: np.ndarray):
        eight = self.config.eight_way
        pess = self._pessimistic(1)
        for dist in (pess, optimistic):
            if (
                self.candidate
                and self.candidate[0] == U
                and self.candidate[1] == (dist is pess)
                and all(dist[y, x] >= U for x, y in self.candidate[2])
            ):
                return self.candidate[2]
            path = clearance.shortest_path(dist, U, self.start, eight)
            if path:
                self.candidate = (U, dist is pess, path)
                self.path = path
                return path
        return None

    def segments(self, mask: np.ndarray, claimed: set) -> list[tuple[int, int, int, int]]:
        """[(lane, lo, hi, cells)] runs of rows with work in each lane, minus claimed rows."""
        out = []
        for c in self.centres:
            counts = mask[:, self.lane_cols[c]].sum(axis=1)
            run = []
            for y in np.flatnonzero(counts):
                if (c, y) in claimed:
                    continue
                if run and y - run[-1] > self.config.gap + 1:
                    out.append((c, run[0], run[-1], int(sum(counts[r] for r in run))))
                    run = []
                run.append(int(y))
            if run:
                out.append((c, run[0], run[-1], int(sum(counts[r] for r in run))))
        return out

    # ---------------- Planning

    def _steps(self, a: Cell, b: Cell) -> float:
        dx, dy = abs(a[0] - b[0]), abs(a[1] - b[1])
        if self.config.eight_way:
            return max(dx, dy) + (2**0.5 - 1) * min(dx, dy)
        return dx + dy

    def _reached(self, index: int, point: Cell) -> bool:
        """At the point, or next to it while a drone with no job sits on it."""
        pos = self._positions[index]
        if pos == point:
            return True
        if self.config.eight_way:
            adjacent = max(abs(pos[0] - point[0]), abs(pos[1] - point[1])) == 1
        else:
            adjacent = self._steps(pos, point) == 1
        return adjacent and any(
            p == point and i not in self.jobs for i, p in self._positions.items() if i != index
        )

    def plan(self, positions: dict[int, Cell], paused=frozenset()) -> dict[int, Job]:
        """Update jobs for the drones' current cells; returns {drone index: job} of busy drones.

        Drones are handled in the iteration order of `positions` (use index order).
        """
        self._positions = dict(positions)
        if self.done or self.check_proven():
            self.jobs.clear()
            return {}
        c = self.config
        tiers = self.compute_work()
        work = np.logical_or.reduce(tiers)
        self.work = work
        height = c.height
        for index, pos in self._positions.items():
            job = self.jobs.get(index)
            if not job:
                continue
            last, ticks = self.stall.get(index, (None, 0))
            ticks = ticks + 1 if last == pos else 0
            self.stall[index] = (pos, ticks)
            if not job.scan and self._reached(index, job.entry):
                job.scan = True
            ys = sorted((job.entry[1], job.end[1]))
            if job.scan:
                y = pos[1]
                ys = (y - 1, job.end[1] + 1) if job.end[1] >= y else (job.end[1] - 1, y + 1)
            lo = max(0, ys[0] if job.scan else ys[0] - 1)
            hi = min(height - 1, ys[1] if job.scan else ys[1] + 1)
            left = work[lo : hi + 1, self.lane_cols[job.lane]].any()
            if (
                not left
                or (job.scan and self._reached(index, job.end))
                or (c.stall is not None and ticks >= c.stall)
            ):
                del self.jobs[index]
                self.stall.pop(index, None)
        idle = sorted(i for i in self._positions if i not in self.jobs and i not in paused)
        for index in idle:
            claimed = self._claimed_rows()
            segs = next((found for tier in tiers if (found := self.segments(tier, claimed))), None)
            if not segs:
                continue
            self._take(index, self._pick(index, segs))
        return dict(self.jobs)

    def job_done(self, index: int) -> None:
        """The executor finished (or abandoned) the drone's job: its rows go back to the pool."""
        self.jobs.pop(index, None)
        self.stall.pop(index, None)

    def _claimed_rows(self) -> set[tuple[int, int]]:
        claimed = set()
        r = self.config.along
        for index, job in self.jobs.items():
            a = self._positions[index][1] if job.scan else job.entry[1]
            b = job.end[1]
            for y in range(min(a, b) - r, max(a, b) + r + 1):
                claimed.add((job.lane, y))
        return claimed

    def _flight(self, lo: int, hi: int) -> tuple[int, int]:
        """Rows to fly so a (2 * along + 1)-row view covers rows lo..hi, as (a, b) with a != b."""
        height, r = self.config.height, self.config.along
        if hi - lo >= 2 * r:
            a, b = lo + r, hi - r
        else:
            a = b = min(max((lo + hi) // 2, 0), height - 1)
        if a == b:
            b = a + 1 if a + 1 <= height - 1 else a - 1
        return a, b

    def _pick(self, index: int, segs) -> tuple[int, Cell, Cell]:
        c = self.config
        here = self._positions[index]
        slow = max(1, c.scan_slow)
        best, best_key = None, None
        for lane, lo, hi, cells in segs:
            a, b = self._flight(lo, hi)
            for entry, end in (((lane, a), (lane, b)), ((lane, b), (lane, a))):
                trip = self._steps(here, entry)
                if c.assign == "rate":
                    key = -cells / (trip + abs(end[1] - entry[1]) * slow + 1)
                else:
                    key = trip + (c.group_penalty if self.group_of.get(lane) != index else 0)
                key = (key, -cells, abs(lane - here[0]))
                if best_key is None or key < best_key:
                    best, best_key = (lane, entry, end), key
        return best

    def _take(self, index: int, seg: tuple[int, Cell, Cell]) -> None:
        lane, entry, end = seg
        if self._positions[index] == entry:
            # Nothing is read without moving: start one row further back, or fly it reversed.
            back = (entry[0], entry[1] + (1 if end[1] < entry[1] else -1))
            if 0 <= back[1] < self.config.height:
                entry = back
            else:
                entry, end = end, entry
        self._next_id += 1
        self.jobs[index] = Job(lane, entry, end, False, self._next_id)
        self.stall[index] = (self._positions[index], 0)
