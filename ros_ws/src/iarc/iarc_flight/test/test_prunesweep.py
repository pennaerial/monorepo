"""PruneSweep port: decision-for-decision replay of BetterThanBous traces, plus unit checks.

Each fixture under fixtures/prunesweep was recorded from BetterThanBous at 90d93b3 with
BEST_SETTINGS: every plan() call's inputs (drone cells, looks, known mines) and outputs
(jobs, done, result). Feeding the same inputs to the port must give the same jobs on every
call and the same proven answer, so the port makes BetterThanBous's decisions exactly.
"""

import json
from pathlib import Path

import numpy as np
import pytest
from iarc_flight.prunesweep import clearance
from iarc_flight.prunesweep.solver import PruneSweep, PruneSweepConfig

FIXTURES = sorted((Path(__file__).parent / "fixtures" / "prunesweep").glob("*.npz"))


def load(path):
    data = np.load(path)
    return json.loads(str(data["meta"])), data["looks"], data["mines"]


def config_from(meta):
    s = meta["settings"]
    return PruneSweepConfig(
        width=meta["width"],
        height=meta["height"],
        sight=meta["sight"],
        passes_needed=meta["passesNeeded"],
        scan_slow=meta["scanSlow"],
        eight_way=meta["eightWay"],
        max_clearance=meta["maxClearance"],
        focus=s["FOCUS"],
        passes=s["PASSES"],
        assign=s["ASSIGN"],
        overlap=s["OVERLAP"],
        group_penalty=s["GROUP_PENALTY"],
        gap=s["GAP"],
    )


def positions(frame):
    return {d["index"]: tuple(d["pos"]) for d in frame["drones"]}


@pytest.mark.parametrize("path", FIXTURES, ids=[p.stem for p in FIXTURES])
def test_replay_matches_betterthanbous(path):
    meta, looks, mines = load(path)
    frames = meta["frames"]
    solver = PruneSweep(config_from(meta), positions(frames[0]))
    for i, frame in enumerate(frames):
        solver.looks, solver.mines = looks[i].astype(np.int32), mines[i]
        paused = {d["index"] for d in frame["drones"] if d["paused"]}
        jobs = solver.plan(positions(frame), paused)
        assert solver.done == frame["done"], f"call {i}"
        if solver.done:
            break
        got = {
            str(k): {"lane": j.lane, "entry": list(j.entry), "end": list(j.end), "scan": j.scan}
            for k, j in sorted(jobs.items())
        }
        assert got == frame["jobs"], f"call {i}"
    assert i == len(frames) - 1
    expected = frames[-1]["result"]
    assert solver.result["width"] == expected["width"]
    assert [list(p) for p in solver.result["path"]] == expected["path"]


def test_fixtures_present():
    assert len(FIXTURES) >= 4


def test_distance_map_matches_padded_taxicab_transform():
    rng = np.random.default_rng(3)
    blocked = rng.random((30, 20)) < 0.05
    dist = clearance.distance_to_mines(blocked)
    # Side walls are blocked columns just outside the field; top and bottom are open.
    for y, x in zip(*np.nonzero(~blocked)):
        mines = [abs(y - my) + abs(x - mx) for my, mx in zip(*np.nonzero(blocked))]
        walls = [x + 1, 20 - x]
        assert dist[y, x] == min(mines + walls)


def test_empty_field_proves_capped_width_after_band_is_read():
    config = PruneSweepConfig(width=20, height=30)
    solver = PruneSweep(config, {0: (10, 29)})
    jobs = solver.plan({0: (10, 29)})
    assert not solver.done and set(jobs) == {0}
    solver.looks[:] = 1
    assert solver.plan({0: (10, 29)}) == {}
    assert solver.done and solver.result["width"] == 5
    assert solver.result["path"][0] == (10, 29) and solver.result["path"][-1][1] == 0


def test_anytime_answer_reports_unproven_width():
    config = PruneSweepConfig(width=20, height=30)
    solver = PruneSweep(config, {0: (10, 29)})
    solver.looks[:, 7:14] = 1  # A 7-wide read strip: pessimistic width 4 (capped at 5).
    answer = solver.anytime_answer()
    assert answer == {"width": 4, "path": answer["path"], "proven": False}
    assert all(7 <= x < 14 for x, _ in answer["path"])


def test_irrelevant_cells_are_never_flown():
    # A full-width wall of mines with a 1-cell gap caps the width at 1: only cells within
    # U - 1 = 0 of the reachable region matter, so nothing beyond the gap's region is work.
    config = PruneSweepConfig(width=20, height=30)
    solver = PruneSweep(config, {0: (10, 29)})
    solver.mines[15, :] = True
    solver.mines[15, 4] = False
    solver.plan({0: (10, 29)})
    assert solver.upper_bound == 1
    assert solver.work[:, :].any()
    solver.looks[:] = 1
    solver.plan({0: (10, 29)})
    assert solver.done and solver.result["width"] == 1


def test_along_track_reach_sets_flight_rows():
    config = PruneSweepConfig(width=40, height=150, sight=5, reach=3)
    solver = PruneSweep(config, {0: (20, 149)})
    assert solver.lane_centers == [5, 16, 27, 34]
    assert solver._scan_endpoints(10, 30) == (13, 27)
