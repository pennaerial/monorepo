"""Tests for tools/ghost_drone.py's Mirror, where the ghost is for a given drone it mirrors."""

import numpy as np
from iarc_flight.tools.ghost_drone import Mirror


# uav_0's path (0, 0) to (10, 6) and the ghost's (0, 6) to (10, 0), as in the crossing missions
def crossing() -> Mirror:
    return Mirror(
        *(np.array(v, dtype=float) for v in ([0, 0, -3], [10, 6, -3], [0, 6, -3], [10, 0, -3]))
    )


# The ghost is as far along its path as the drone is along its own; a sideways dodge doesn't move
# it, and before the start or past the end it parks there, still
def test_progress_matches_and_clamps():
    m, still = crossing(), np.zeros(3)
    dodge = np.array([-3.0, 5.0, 0.0]) / np.hypot(3, 5)  # 1 m across uav_0's path
    position, _, f = m.at(np.array([5.0, 3.0, -3.0]) + dodge, still)
    np.testing.assert_allclose(position, [5.0, 3.0, -3.0], atol=1e-9)
    assert f == 0.5
    for p, parked in (
        ([-1.0, 0.0, -2.4], [0.0, 6.0, -3.0]),
        ([11.0, 7.0, -3.0], [10.0, 0.0, -3.0]),
    ):
        position, velocity, _ = m.at(np.array(p), np.array([0.5, 0.3, 0.0]))
        np.testing.assert_allclose(position, parked)
        np.testing.assert_allclose(velocity, 0.0)


# Mid-path, the ghost moves along its own path as fast as the drone progresses along its own
def test_velocity_follows_progress():
    _, velocity, _ = crossing().at(np.array([5.0, 3.0, -3.0]), np.array([0.5, 0.3, 0.0]))
    np.testing.assert_allclose(velocity, [0.5, -0.3, 0.0], atol=1e-9)
