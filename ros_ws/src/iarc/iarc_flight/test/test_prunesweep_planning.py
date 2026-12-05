"""Field grid, camera coverage and the PruneSweep search planner, closed-loop without Gazebo."""

import math

import numpy as np
import pytest
from iarc_flight.minemap import FrameContext, FrameProjector, MineEstimate, MineMap
from iarc_flight.planning import PruneSweepPlanner
from iarc_flight.prunesweep import clearance
from iarc_flight.survey_grid import Coverage, FieldGrid, footprint_radii

HFOV, W, H = 1.74, 1280, 960  # x500_mono_cam_down (gz-models/models/mono_cam/model.sdf).
FX = (W / 2) / math.tan(HFOV / 2)
K = (FX, 0, W / 2, 0, FX, H / 2, 0, 0, 1)


def level_frame(north, east, altitude=3.0, stamp=0.0):
    """A level, north-facing downward camera frame over local NED (north, east)."""
    return FrameContext(stamp, (north, east, -altitude), (1, 0, 0, 0), K, W, H)


def test_field_is_the_40_by_150_competition_grid():
    grid = FieldGrid()
    assert (grid.width, grid.height) == (40, 150)
    assert grid.cell_of_enu(0.0, 5.01) == (20, 149)  # Start edge centre: the walker's start.
    assert grid.cell_of_enu(-12.19, 96.43) == (0, 0)
    assert grid.cell_of_enu(0.0, 4.9) is None
    assert grid.cell_of_enu(0.0, 4.9, clamp=True) == (20, 149)
    shifted = FieldGrid(origin_enu=(2.0, 3.0, 0.0))
    for cell in ((0, 0), (20, 149), (39, 75)):
        assert shifted.cell_of_ned(shifted.centre_ned(cell)) == cell
    north, east = shifted.centre_ned((20, 149))
    assert math.isclose(east, 0.3048 - 2.0) and math.isclose(north, 5.3048 - 3.0)


def test_footprint_radii_for_the_default_camera():
    assert footprint_radii(3.0) == (5, 3)  # 11 cells across, 7 along, with 0.3 m margins.
    assert footprint_radii(3.0, margin=0.0) == (5, 4)
    assert footprint_radii(1.0)[0] < footprint_radii(3.0)[0]


def test_coverage_counts_cells_once_per_pass():
    grid = FieldGrid()
    coverage = Coverage(grid)
    north, east = grid.centre_ned((20, 100))
    projector = FrameProjector(level_frame(north, east))
    polygon = coverage.footprint(projector)
    across, along = np.ptp(polygon, axis=0)  # ENU (east, north) extents.
    assert across == pytest.approx(2 * 3.1 * math.tan(HFOV / 2))
    assert along == pytest.approx(across * H / W)
    coverage.begin_pass()
    first = coverage.observe(projector)
    rows, cols = np.nonzero(coverage.looks)
    assert first == len(rows) and 11 <= np.ptp(cols) + 1 <= 12 and 8 <= np.ptp(rows) + 1 <= 9
    assert (20, 100) in set(zip(cols, rows))
    assert coverage.observe(projector) == 0  # Same pass: no new readings.
    coverage.begin_pass()
    assert coverage.observe(projector) == first
    assert coverage.looks.max() == 2


def test_coverage_inset_shrinks_the_read_area():
    grid = FieldGrid()
    north, east = grid.centre_ned((20, 100))
    loose, tight = Coverage(grid), Coverage(grid, inset=0.6)
    for c in (loose, tight):
        c.begin_pass()
    projector = FrameProjector(level_frame(north, east))
    assert tight.observe(projector) < loose.observe(projector)


def test_mine_cells_with_and_without_margin():
    grid = FieldGrid()
    north, east = grid.centre_ned((10, 50))
    mine = MineEstimate(0, [north, east, 0.0], 0.9, 2, 0.0, 0.0)
    outside = MineEstimate(1, [0.0, 0.0, 0.0], 0.9, 2, 0.0, 0.0)  # South of the start edge.
    mine_map = MineMap()
    mine_map.mines = [mine, outside]
    assert list(zip(*np.nonzero(mine_map.mine_mask(grid)))) == [(50, 10)]
    assert mine_map.mine_mask(grid, margin=0.65).sum() == 5  # The cell and its 4 side neighbours.
    assert mine_map.mine_mask(grid, min_observations=3).sum() == 0


def true_mines(grid, seed, rate=0.0225):
    rng = np.random.default_rng(seed)
    mines = np.zeros((grid.height, grid.width), dtype=bool)
    cells = [(x, y) for y in range(3, grid.height - 3) for x in range(grid.width)]
    for i in rng.choice(len(cells), round(rate * grid.width * grid.height), replace=False):
        x, y = cells[i]
        mines[y, x] = True
    return mines


def fly(planner, mine_map, truth, start, step=0.5, max_legs=400):
    """Fly every target in a straight line, taking a level frame every `step` metres; mines in
    read cells are reported to the map at their cell centres (a perfect detector)."""
    grid, position, stamp, legs = planner.grid, np.asarray(start, float), 0.0, 0
    planner.set_home(position)
    while (target := planner.next_target(position, elapsed=stamp)) is not None:
        legs += 1
        assert legs <= max_legs, "planner did not finish"
        goal = np.array([target.x, target.y, target.z])
        n = max(1, math.ceil(np.linalg.norm(goal - position) / step))
        for p in np.linspace(position, goal, n + 1)[1:]:
            stamp += step / 2.0
            frame = level_frame(p[0], p[1], -p[2], stamp)
            mine_map.start_frame(frame, [])
            polygon = planner.coverage.footprint(FrameProjector(frame))
            for row, col in zip(*np.nonzero(planner.coverage.cells_inside(polygon) & truth)):
                north, east = grid.centre_ned((col, row))
                mine_map.observe([north, east, 0.0], 1.0, stamp)
        position = goal
    return legs


@pytest.mark.parametrize("seed", [0, 1])
def test_closed_loop_survey_proves_the_true_widest_path(seed):
    mine_map = MineMap(association_radius=0.1)
    planner = PruneSweepPlanner(altitude=3.0, mine_map=mine_map)
    truth = true_mines(planner.grid, seed)
    legs = fly(planner, mine_map, truth, start=(0.0, 0.0, -3.0))
    assert planner.complete and planner.end_reason == "proven"
    start = clearance.start_cell(planner.grid.width, planner.grid.height)
    true_dist = clearance.distance_to_mines(truth)
    best, _ = clearance.widest_region(true_dist, start, planner.config.max_clearance)
    answer = planner.answer
    assert answer["proven"] and answer["width"] == best
    assert all(true_dist[y, x] >= best for x, y in answer["path"])  # Safe on the true map.
    assert answer["path"][0] == start and answer["path"][-1][1] == 0
    meta = planner.metadata()
    assert meta["answer"]["clearance_cells"] == best and meta["passes"] == legs - 1


def test_closed_loop_skips_cells_that_cannot_change_the_answer():
    # A mine column walls off the right-hand quarter of the field from the start: its cells
    # are not within U - 1 of the start's region, so they are never flown.
    mine_map = MineMap(association_radius=0.1)
    planner = PruneSweepPlanner(altitude=3.0, mine_map=mine_map)
    truth = np.zeros((planner.grid.height, planner.grid.width), dtype=bool)
    truth[3:-3, 29] = True
    fly(planner, mine_map, truth, start=(0.0, 0.0, -3.0))
    assert planner.end_reason == "proven" and planner.answer["width"] == 5
    assert (planner.coverage.looks[10:-10, 36:] == 0).all()
    path_mask = np.zeros_like(truth)
    for x, y in planner.answer["path"]:
        path_mask[y, x] = True
    band = clearance.clearance_band(path_mask, 5)
    assert (planner.coverage.looks[band] > 0).all()  # The answer's band was read.


def test_deadline_ends_the_survey_with_an_unproven_answer():
    planner = PruneSweepPlanner(altitude=3.0, mine_map=MineMap(), deadline=10.0)
    planner.set_home((0.0, 0.0, -3.0))
    first = planner.next_target((0.0, 0.0, -3.0), elapsed=0.0)
    assert first.mode == "move" and first.z == -3.0
    home = planner.next_target((first.x, first.y, first.z), elapsed=11.0)
    assert home == planner.home
    assert planner.next_target((0.0, 0.0, -3.0), elapsed=12.0) is None
    assert planner.end_reason == "deadline" and planner.answer["proven"] is False
    assert planner.metadata()["answer"]["clearance_cells"] == 0  # Nothing was read.


def test_replacement_overrides_the_survey():
    from iarc_flight.trajectories.min_snap import Keyframe

    planner = PruneSweepPlanner(altitude=3.0, mine_map=MineMap())
    planner.set_home((0.0, 0.0, -3.0))
    planner.next_target((0.0, 0.0, -3.0))
    planner.replace_path([Keyframe(x=30, y=2, z=-3, yaw=0)])
    assert (planner.next_target((0.0, 0.0, -3.0)).x, planner.end_reason) == (30, "replaced")
    assert planner.next_target((30, 2, -3)) == planner.home
    assert planner.next_target((0, 0, -3)) is None and planner.complete
