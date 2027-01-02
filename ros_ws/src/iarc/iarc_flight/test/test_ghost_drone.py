"""Tests for tools/ghost_drone.py: when the ghost starts and the path it flies."""

from pathlib import Path

import numpy as np
import yaml
from iarc_flight.tools.ghost_drone import ghost_trajectory, progress, time_at

MISSIONS = Path(__file__).resolve().parents[1] / "missions"
UAV_0 = (np.array([0.0, 0.0, -3.0]), np.array([10.0, 6.0, -3.0]))  # uav_0's crossing path
GHOST = (np.array([0.0, 6.0, -3.0]), np.array([10.0, 0.0, -3.0]))  # uav_1's, in uav_0's frame


# Progress is the fraction along the line: a sideways dodge doesn't change it, and it is clamped
# to 0 before the start and 1 past the end
def test_progress_ignores_dodges_and_clamps():
    across = np.array([-6.0, 10.0, 0.0]) / np.hypot(6, 10)  # 1 m across uav_0's path
    assert progress(np.array([5.0, 3.0, -3.0]) + across, *UAV_0) == 0.5
    assert progress(np.array([-1.0, 0.0, -2.4]), *UAV_0) == 0.0
    assert progress(np.array([11.0, 7.0, -3.0]), *UAV_0) == 1.0


# The ghost plans uav_1's crossing like TrackMode would: from start to end, as long as uav_0's
# mirror-image path, and starting level with uav_0 lands it at the matching fraction
def test_ghost_flies_the_missions_path():
    mission = yaml.safe_load((MISSIONS / "iarc_drone_cbf_hw_1.yaml").read_text())
    ghost = ghost_trajectory(mission, *GHOST)
    theirs = ghost_trajectory(mission, *UAV_0)
    np.testing.assert_allclose(ghost.sample(0.0).position, GHOST[0], atol=1e-9)
    np.testing.assert_allclose(ghost.sample(ghost.total_time).position, GHOST[1], atol=1e-6)
    assert abs(ghost.total_time - theirs.total_time) < 0.1
    t = time_at(ghost, *GHOST, 0.5)
    assert abs(progress(ghost.sample(t).position, *GHOST) - 0.5) < 0.02
