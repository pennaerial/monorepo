"""Replaceable high-level search policy and route management, independent of ROS.

plan_path() is the fixed lane survey; PruneSweepPlanner is the adaptive one. Route
replacement and return-home handling live in the planner classes, not in the flight mode.
"""

from collections import deque

import numpy as np

from iarc_flight.prunesweep import (
    Coverage,
    FieldGrid,
    PruneSweep,
    PruneSweepConfig,
    footprint_radii,
    mine_cells,
)
from iarc_flight.trajectories.min_snap import Keyframe

# Competition arena in Gazebo ENU; kept independent of the simulation package.
FIELD_X = (-12.192, 12.192)
FIELD_Y = (5.0, 96.44)


def enu_to_ned(point, origin=(0.0, 0.0, 0.0)) -> np.ndarray:
    """Convert a world ENU point using the world ENU location of the NED origin."""
    east, north, up = np.asarray(point, dtype=float) - np.asarray(origin, dtype=float)
    return np.array([north, east, -up])


def plan_path(altitude: float = 3.0, origin=(0.0, 0.0, 0.0), mine_map=None) -> list[Keyframe]:
    """Seven alternating lanes, ending at rest, with fixed north yaw.

    Placeholder policy: replace this function with the new planning algorithm.
    mine_map is available for future planning; the placeholder does not use it.
    The 3 m survey altitude and downward X500 camera give nominal overlapping
    footprints across the whole field. No mine ground truth is used here.
    """
    width = FIELD_X[1] - FIELD_X[0]
    # Centre one scan lane in each of seven equal-width strips.
    lanes = FIELD_X[0] + (np.arange(7) + 0.5) * width / 7
    near, far = FIELD_Y[0] + 2.0, FIELD_Y[1] - 2.0
    targets = []
    for i, east in enumerate(lanes):
        # Alternate north/south travel while keeping the camera's yaw fixed.
        for north in (near, far) if i % 2 == 0 else (far, near):
            p = enu_to_ned((east, north, origin[2] + altitude), origin)
            targets.append(Keyframe(x=p[0], y=p[1], z=p[2], yaw=0.0, mode="scan"))
    return targets


class SearchPlanner:
    """Own remaining targets, deferred replacements, and automatic return home."""

    def __init__(self, altitude=3.0, origin=(0, 0, 0), mine_map=None, tolerance=0.3, ground_z=0):
        """Call the replaceable policy once and initialize a fresh route."""
        self.mine_map = mine_map  # Live map reference for future adaptive planning.
        self._queue = deque(plan_path(altitude, origin, mine_map))
        self.pending_path = None
        self.home = None
        self.returning = self.complete = False
        self.tolerance, self.ground_z = tolerance, ground_z

    def set_home(self, position) -> None:
        """Capture the measured post-takeoff position as the final return target."""
        self.home = Keyframe(x=position[0], y=position[1], z=position[2], yaw=0, mode="scan")

    def replace_path(self, waypoints: list[Keyframe]) -> None:
        """Validate a replacement; the latest request wins at the next stopped waypoint."""
        validated = [Keyframe.model_validate(k).model_copy(deep=True) for k in waypoints]
        if any(
            not np.all(np.isfinite([k.x, k.y, k.z, k.yaw])) or k.z >= self.ground_z
            for k in validated
        ):
            raise ValueError("Replacement targets must be finite and above the NED ground plane")
        self.pending_path = validated

    def metadata(self) -> dict:
        """Planner details for the exported map."""
        return {"planner": "lanes"}

    def next_target(self, position, elapsed: float | None = None) -> Keyframe | None:
        """Select the next target at a stop, or report completion after returning home."""
        if self.home is None:
            raise RuntimeError("Set home before requesting a flight target")
        if self.pending_path is not None:
            self._queue, self.pending_path = deque(self.pending_path), None
            self.returning = self.complete = False
        while True:
            if not self._queue:
                if self.returning:
                    self.complete = True
                    return None
                self.returning = True
                self._queue.append(self.home)
            target = self._queue.popleft()
            if (
                np.linalg.norm(np.asarray(position) - [target.x, target.y, target.z])
                >= self.tolerance
            ):
                return target


class PruneSweepPlanner:
    """Single-drone PruneSweep survey with the SearchPlanner interface.

    At each stop it asks the solver for the drone's next lane run: a "move" leg to the run's
    entry, then a "scan" leg along the lane to its end. Every leg starts a new coverage pass.
    The survey ends when the widest path is proven, when the solver has no work left, or at
    `deadline` seconds of search; the answer at that point is kept in `answer`. Then it flies
    home. A replace_path() call overrides the survey, as with SearchPlanner.
    """

    def __init__(
        self,
        altitude=3.0,
        origin=(0, 0, 0),
        mine_map=None,
        tolerance=0.3,
        ground_z=0,
        config: PruneSweepConfig | None = None,
        inset: float = 0.3,
        deadline: float | None = None,
        camera_offset_frd=(0.0, 0.0, -0.1),
    ):
        """Build the field grid and coverage, and hook coverage into the mine map's frames."""
        self.grid = FieldGrid(origin_enu=tuple(float(v) for v in origin))
        if config is None:
            sight, reach = footprint_radii(altitude, margin=inset)
            config = PruneSweepConfig(
                width=self.grid.width, height=self.grid.height, sight=sight, reach=reach, stall=None
            )
        self.config = config
        self.coverage = Coverage(self.grid, camera_offset_frd, ground_z, inset)
        self.mine_map = mine_map
        if mine_map is not None:
            mine_map.coverage = self.coverage
        self.altitude, self.deadline = altitude, deadline
        self.tolerance, self.ground_z = tolerance, ground_z
        self.solver = None
        self.home = None
        self.pending_path = None
        self._manual = None  # Replacement targets, once replace_path() has overridden the survey.
        self.answer = None
        self.end_reason = None
        self.returning = self.complete = False

    def set_home(self, position) -> None:
        """Capture the post-takeoff position as the return target and start the solver."""
        self.home = Keyframe(x=position[0], y=position[1], z=position[2], yaw=0, mode="move")
        self.solver = PruneSweep(self.config, {0: self.grid.cell_of_ned(position, clamp=True)})

    def replace_path(self, waypoints: list[Keyframe]) -> None:
        """Validate a replacement; the latest request wins at the next stopped waypoint."""
        SearchPlanner.replace_path(self, waypoints)

    def _end_survey(self, reason: str) -> None:
        self.answer = self.solver.anytime_answer()
        self.end_reason = reason

    def _survey_target(self, position, elapsed) -> Keyframe | None:
        if self.deadline is not None and elapsed is not None and elapsed >= self.deadline:
            self._end_survey("deadline")
            return None
        self.solver.looks = self.coverage.looks
        if self.mine_map is not None:
            self.solver.mines = mine_cells(self.mine_map.mines, self.grid)
        cell = self.grid.cell_of_ned(position, clamp=True)
        for _ in range(3):
            job = self.solver.plan({0: cell}).get(0)
            if self.solver.done:
                self._end_survey("proven")
                return None
            if job is None:
                self._end_survey("no work left")
                return None
            if job.target() != cell:
                break
            self.solver.job_done(0)  # Already there: nothing to fly for this job.
        else:
            self._end_survey("no reachable work")
            return None
        self.coverage.begin_pass()
        north, east = self.grid.centre_ned(job.target())
        mode = "scan" if job.scan else "move"
        return Keyframe(x=north, y=east, z=-self.altitude, yaw=0.0, mode=mode)

    def next_target(self, position, elapsed: float | None = None) -> Keyframe | None:
        """The next leg's target at a stop, home once the survey ends, then None when done."""
        if self.home is None:
            raise RuntimeError("Set home before requesting a flight target")
        if self.pending_path is not None:
            self._manual, self.pending_path = deque(self.pending_path), None
            self.returning = self.complete = False
            if self.end_reason is None:
                self._end_survey("replaced")
        while not self.returning:
            if self._manual is not None:
                if not self._manual:
                    break
                target = self._manual.popleft()
                if np.linalg.norm(np.asarray(position) - [target.x, target.y, target.z]) >= (
                    self.tolerance
                ):
                    return target
                continue
            target = self._survey_target(position, elapsed)
            if target is None:
                break
            return target
        if not self.returning:
            self.returning = True
            if np.linalg.norm(np.asarray(position) - [self.home.x, self.home.y, self.home.z]) >= (
                self.tolerance
            ):
                return self.home
        self.complete = True
        return None

    def metadata(self) -> dict:
        """Planner settings, coverage counts and the answer (path in local NED) for the map."""
        answer = None
        if self.answer is not None:
            path = self.answer["path"] or []
            answer = {
                "clearance_cells": self.answer["width"],
                "proven": self.answer["proven"],
                "path_cells": [list(c) for c in path],
                "path_ned": [list(self.grid.centre_ned(c)) for c in path],
            }
        return {
            "planner": "prunesweep",
            "survey_end": self.end_reason,
            "answer": answer,
            "sight_cells": self.config.sight,
            "reach_cells": self.config.along,
            "passes": self.coverage.pass_id,
            "coverage_frames": self.coverage.frames,
            "cells_read": int((self.coverage.looks > 0).sum()),
        }
