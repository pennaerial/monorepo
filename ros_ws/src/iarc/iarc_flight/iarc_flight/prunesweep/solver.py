"""PruneSweep: boustrophedon lanes that skip every cell that can no longer change the answer.

Ported from BetterThanBous (prunesweep.py at 90d93b3, with its BEST_SETTINGS as defaults).
The planner proves the widest walkable path from the bottom-centre cell to the top row:

- The optimistic map counts unread cells as free, so its widest path (U, capped at
  max_clearance) is an upper bound on the true width.
- The pessimistic map counts every cell short of passes_needed clean readings as a mine,
  so any path on it is safe at its width. When it connects at U, the answer is proven.
- Let S be the cells joined to the start at level U on the optimistic map. Only unread
  cells within U - 1 of S can change whether a crossing is possible or proven at U.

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

from iarc_flight.prunesweep import clearance

Cell = tuple[int, int]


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
    def along_track_radius(self) -> int:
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
        self._candidate: tuple[int, bool, list[Cell]] | None = None
        self.upper_bound = 0
        self.work = None  # bool [y, x]: cells still worth reading.
        self.result = None  # {"width", "path"} once proven.
        self._positions: dict[int, Cell] = dict(positions)
        self._next_id = 0
        self._build_lanes()

    # ---------------- Maps and proof

    @property
    def done(self) -> bool:
        return self.result is not None

    def _verified_clearance(self, required_looks: int) -> np.ndarray:
        blocked = self.mines | (self.looks < required_looks)
        x, y = self.start
        blocked[y, x] = False  # The walker stands there.
        return clearance.distance_to_mines(blocked, self.config.eight_way)

    def anytime_answer(self) -> dict:
        """Return the best certified path, even if its clearance is yet to be proven optimal."""
        if self.done:
            return {**self.result, "proven": True}

        c = self.config
        verified = self._verified_clearance(c.passes_needed)
        width, region = clearance.widest_region(verified, self.start, c.max_clearance, c.eight_way)
        path = clearance.shortest_path(region, self.start, c.eight_way) if width else None
        return {"width": width, "path": path, "proven": False}

    # ---------------- Lanes

    def _build_lanes(self) -> None:
        width, r = self.config.width, self.config.sight
        pitch = 2 * r + 1
        self.lane_centers = sorted({min(cx, width - 1 - r) for cx in range(r, width + r, pitch)})
        self.lane_cols = {c: [] for c in self.lane_centers}
        for col in range(width):
            self.lane_cols[min(self.lane_centers, key=lambda c: (abs(c - col), c))].append(col)
        n = len(self._positions)
        self.group_of = {}
        order = sorted(self._positions, key=lambda i: self._positions[i][0])
        for k, index in enumerate(order):
            for c in self.lane_centers[
                k * len(self.lane_centers) // n : (k + 1) * len(self.lane_centers) // n
            ]:
                self.group_of[c] = index

    # ---------------- What is still worth reading

    def _work_tiers(self, region: np.ndarray) -> list[np.ndarray]:
        """Return work masks in assignment priority, reusing the upper-bound region."""
        c = self.config
        width = self.upper_bound
        needs_reading = ~self.mines & (self.looks < c.passes_needed)
        band_only = c.cover == "band" or (
            c.cover == "auto" and c.passes_needed * max(1, c.scan_slow) >= c.cost_switch
        )
        prioritize_band = (
            band_only or c.focus == "path" or (c.focus == "auto" and c.passes_needed > 1)
        )

        first_pass_only = c.passes == "band" and c.passes_needed > 1
        near = clearance.clearance_band(region, width, c.eight_way) & needs_reading
        first_pass = self.looks < 1
        broad_work = near & first_pass if first_pass_only else near
        revisit_band = first_pass_only and (c.overlap or not broad_work.any())
        if not (prioritize_band or revisit_band):
            return [broad_work]

        path = self._candidate_path(region)
        path_mask = np.zeros_like(self.mines)
        if path:
            xs, ys = zip(*path)
            path_mask[ys, xs] = True
        band_work = clearance.clearance_band(path_mask, width, c.eight_way) & needs_reading
        if band_only:
            return [band_work]
        if prioritize_band:
            return [band_work, broad_work]
        return [broad_work, band_work & ~first_pass]

    def _candidate_path(self, region: np.ndarray) -> list[Cell] | None:
        """Prefer a route read once, then reuse a still-valid candidate on the chosen map."""
        c = self.config
        width = self.upper_bound
        read_once = False
        # With one required pass, the proof check has already ruled out a read route.
        if c.passes_needed > 1:
            one_pass = clearance.reachable_region(
                self._verified_clearance(1), width, self.start, c.eight_way
            )
            if one_pass[0].any():
                region = one_pass
                read_once = True

        if self._candidate is not None:
            cached_width, cached_read_once, path = self._candidate
            if (
                cached_width == width
                and cached_read_once == read_once
                and all(region[y, x] for x, y in path)
            ):
                return path
        path = clearance.shortest_path(region, self.start, c.eight_way)
        if path:
            self._candidate = (width, read_once, path)
        return path

    def _segments(
        self, mask: np.ndarray, claimed: set[tuple[int, int]]
    ) -> list[tuple[int, int, int, int]]:
        """[(lane, lo, hi, cells)] runs of rows with work in each lane, minus claimed rows."""
        out = []
        for c in self.lane_centers:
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

    def _transit_cost(self, a: Cell, b: Cell) -> float:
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
            adjacent = self._transit_cost(pos, point) == 1
        return adjacent and any(
            p == point and i not in self.jobs for i, p in self._positions.items() if i != index
        )

    def plan(self, positions: dict[int, Cell], paused=frozenset()) -> dict[int, Job]:
        """Update jobs for the drones' current cells; returns {drone index: job} of busy drones.

        Existing jobs are updated in the order of `positions`. Idle drones are assigned by ID.
        """
        self._positions = dict(positions)
        if self.done:
            return {}

        c = self.config
        optimistic = clearance.distance_to_mines(self.mines, c.eight_way)
        self.upper_bound, region = clearance.widest_region(
            optimistic, self.start, c.max_clearance, c.eight_way
        )
        if self.upper_bound == 0:
            self.result = {"width": 0, "path": None}
            self.jobs.clear()
            return {}

        verified = self._verified_clearance(c.passes_needed)
        verified_region = clearance.reachable_region(
            verified, self.upper_bound, self.start, c.eight_way
        )
        if verified_region[0].any():
            self.result = {
                "width": self.upper_bound,
                "path": clearance.shortest_path(verified_region, self.start, c.eight_way),
            }
            self.jobs.clear()
            return {}

        tiers = self._work_tiers(region)
        self.work = np.logical_or.reduce(tiers)
        self._update_jobs(self.work)
        idle = sorted(i for i in self._positions if i not in self.jobs and i not in paused)
        for index in idle:
            claimed = self._claimed_rows()
            for tier in tiers:
                segments = self._segments(tier, claimed)
                if segments:
                    self._assign_job(index, self._choose_segment(index, segments))
                    break
        return dict(self.jobs)

    def _update_jobs(self, work: np.ndarray) -> None:
        """Start scans at their entry and release finished or obsolete jobs."""
        for index, pos in self._positions.items():
            job = self.jobs.get(index)
            if not job:
                continue
            last, ticks = self.stall.get(index, (None, 0))
            ticks = ticks + 1 if last == pos else 0
            self.stall[index] = (pos, ticks)
            if not job.scan and self._reached(index, job.entry):
                job.scan = True
            start_row = pos[1] if job.scan else job.entry[1]
            end_row = job.end[1]
            lo = max(0, min(start_row, end_row) - 1)
            hi = min(self.config.height - 1, max(start_row, end_row) + 1)
            has_work = work[lo : hi + 1, self.lane_cols[job.lane]].any()
            stall_limit = self.config.stall
            if (
                not has_work
                or (job.scan and self._reached(index, job.end))
                or (stall_limit is not None and ticks >= stall_limit)
            ):
                self.job_done(index)

    def job_done(self, index: int) -> None:
        """The executor finished (or abandoned) the drone's job: its rows go back to the pool."""
        self.jobs.pop(index, None)
        self.stall.pop(index, None)

    def _claimed_rows(self) -> set[tuple[int, int]]:
        claimed = set()
        r = self.config.along_track_radius
        for index, job in self.jobs.items():
            a = self._positions[index][1] if job.scan else job.entry[1]
            b = job.end[1]
            for y in range(min(a, b) - r, max(a, b) + r + 1):
                claimed.add((job.lane, y))
        return claimed

    def _scan_endpoints(self, lo: int, hi: int) -> tuple[int, int]:
        """Rows to fly so a (2 * along + 1)-row view covers rows lo..hi, as (a, b) with a != b."""
        height, r = self.config.height, self.config.along_track_radius
        if hi - lo >= 2 * r:
            a, b = lo + r, hi - r
        else:
            a = b = min(max((lo + hi) // 2, 0), height - 1)
        if a == b:
            b = a + 1 if a + 1 <= height - 1 else a - 1
        return a, b

    def _choose_segment(self, index: int, segments) -> tuple[int, Cell, Cell]:
        c = self.config
        here = self._positions[index]
        slow = max(1, c.scan_slow)
        best, best_key = None, None
        for lane, lo, hi, cells in segments:
            a, b = self._scan_endpoints(lo, hi)
            for entry, end in (((lane, a), (lane, b)), ((lane, b), (lane, a))):
                trip = self._transit_cost(here, entry)
                if c.assign == "rate":
                    key = -cells / (trip + abs(end[1] - entry[1]) * slow + 1)
                else:
                    key = trip + (c.group_penalty if self.group_of.get(lane) != index else 0)
                key = (key, -cells, abs(lane - here[0]))
                if best_key is None or key < best_key:
                    best, best_key = (lane, entry, end), key
        return best

    def _assign_job(self, index: int, segment: tuple[int, Cell, Cell]) -> None:
        lane, entry, end = segment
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
