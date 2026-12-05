"""Replaceable high-level search policy and route management, independent of ROS.

plan_path() is the fixed lane survey; PruneSweepPlanner is the adaptive one. Route
replacement and return-home handling live in the planner classes, not in the flight mode.
"""

from collections import deque

import numpy as np

from iarc_flight.prunesweep import PruneSweep, PruneSweepConfig
from iarc_flight.survey_grid import FIELD_X, FIELD_Y, Coverage, FieldGrid, footprint_radii
from iarc_flight.trajectories.min_snap import Keyframe


def enu_to_ned(point, origin=(0.0, 0.0, 0.0)) -> np.ndarray:
    """Convert a world ENU point using the world ENU location of the NED origin."""
    east, north, up = np.asarray(point, dtype=float) - np.asarray(origin, dtype=float)
    return np.array([north, east, -up])


def plan_path(altitude: float = 3.0, origin=(0.0, 0.0, 0.0), mine_map=None) -> list[Keyframe]:
    """Seven alternating lanes, ending at rest, with fixed north yaw.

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


class _SurveyRoute:
    """Manage queued waypoints, deferred replacement, and the return leg."""

    _home_mode = "scan"

    def __init__(self, tolerance, ground_z):
        self._targets: deque[Keyframe] | None = None
        self.pending_path: list[Keyframe] | None = None
        self.home = None
        self.returning = self.complete = False
        self.tolerance, self.ground_z = tolerance, ground_z

    def set_home(self, position) -> None:
        """Capture the measured post-takeoff position as the final return target."""
        self.home = Keyframe(
            x=position[0], y=position[1], z=position[2], yaw=0, mode=self._home_mode
        )

    def replace_path(self, waypoints: list[Keyframe]) -> None:
        """Validate a replacement; the latest request wins at the next stopped waypoint."""
        validated = [Keyframe.model_validate(k).model_copy(deep=True) for k in waypoints]
        if any(
            not np.all(np.isfinite([k.x, k.y, k.z, k.yaw])) or k.z >= self.ground_z
            for k in validated
        ):
            raise ValueError("Replacement targets must be finite and above the NED ground plane")
        self.pending_path = validated

    def _apply_replacement(self) -> None:
        self._targets, self.pending_path = deque(self.pending_path), None
        self.returning = self.complete = False

    def _survey_target(self, position, elapsed) -> Keyframe | None:
        return None

    def _needs_leg(self, position, target: Keyframe) -> bool:
        return (
            np.linalg.norm(np.asarray(position) - [target.x, target.y, target.z]) >= self.tolerance
        )

    def next_target(self, position, elapsed: float | None = None) -> Keyframe | None:
        """Select the next target at a stop, then return home and finish."""
        if self.home is None:
            raise RuntimeError("Set home before requesting a flight target")
        if self.pending_path is not None:
            self._apply_replacement()
        if not self.returning:
            if self._targets is None:
                target = self._survey_target(position, elapsed)
                if target is not None:
                    return target
            else:
                while self._targets:
                    target = self._targets.popleft()
                    if self._needs_leg(position, target):
                        return target

            self.returning = True
            if self._needs_leg(position, self.home):
                return self.home

        self.complete = True
        return None


class SearchPlanner(_SurveyRoute):
    """Fly the fixed survey route."""

    def __init__(self, altitude=3.0, origin=(0, 0, 0), mine_map=None, tolerance=0.3, ground_z=0):
        super().__init__(tolerance, ground_z)
        self._targets = deque(plan_path(altitude, origin, mine_map))

    def metadata(self) -> dict:
        return {"planner": "lanes"}


class PruneSweepPlanner(_SurveyRoute):
    """Single-drone PruneSweep survey with the SearchPlanner interface.

    At each stop it asks the solver for the drone's next lane run: a "move" leg to the run's
    entry, then a "scan" leg along the lane to its end. Every leg starts a new coverage pass.
    The survey ends when the widest path is proven, when the solver has no work left, or at
    `deadline` seconds of search; the answer at that point is kept in `answer`. Then it flies
    home. A replace_path() call overrides the survey, as with SearchPlanner.
    """

    _home_mode = "move"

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
    ):
        """Build the field grid and coverage, and hook coverage into the mine map's frames."""
        super().__init__(tolerance, ground_z)
        self.grid = FieldGrid(origin_enu=tuple(float(v) for v in origin))
        if config is None:
            sight, reach = footprint_radii(altitude, margin=inset)
            config = PruneSweepConfig(
                width=self.grid.width, height=self.grid.height, sight=sight, reach=reach, stall=None
            )
        self.config = config
        self.coverage = Coverage(self.grid, inset)
        self.mine_map = mine_map
        if mine_map is not None:
            mine_map.coverage = self.coverage
        self.altitude, self.deadline = altitude, deadline
        self.solver = None
        self.answer = None
        self.end_reason = None

    def set_home(self, position) -> None:
        """Start the solver from the post-takeoff position."""
        super().set_home(position)
        self.solver = PruneSweep(self.config, {0: self.grid.cell_of_ned(position, clamp=True)})

    def _apply_replacement(self) -> None:
        super()._apply_replacement()
        if self.end_reason is None:
            self._end_survey("replaced")

    def _end_survey(self, reason: str) -> None:
        self.answer = self.solver.anytime_answer()
        self.end_reason = reason

    def _survey_target(self, position, elapsed) -> Keyframe | None:
        if self.deadline is not None and elapsed is not None and elapsed >= self.deadline:
            self._end_survey("deadline")
            return None
        self.solver.looks = self.coverage.looks
        if self.mine_map is not None:
            self.solver.mines = self.mine_map.mine_mask(self.grid)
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
            "reach_cells": self.config.along_track_radius,
            "passes": self.coverage.pass_id,
            "coverage_frames": self.coverage.frames,
            "cells_read": int((self.coverage.looks > 0).sum()),
        }
