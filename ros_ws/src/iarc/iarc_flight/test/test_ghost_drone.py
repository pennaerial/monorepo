"""Tests for tools/ghost_drone.py's GhostPath, where the ghost is at each moment."""

import numpy as np
from iarc_flight.tools.ghost_drone import GhostPath


# A ghost whose end is its start stays there, still, at any time
def test_stationary():
    start = np.array([5.0, 3.0, -3.0])
    position, velocity = GhostPath(start, start.copy(), 0.5).at(100.0)
    np.testing.assert_allclose(position, start)
    np.testing.assert_allclose(velocity, 0.0)


# A moving ghost waits at start until it starts, moves along the line at speed, then hovers at end
def test_moves_at_speed_then_hovers_at_end():
    path = GhostPath(np.array([0.0, 0.0, -3.0]), np.array([10.0, 0.0, -3.0]), 0.5)
    np.testing.assert_allclose(path.at(0.0)[0], [0.0, 0.0, -3.0])
    position, velocity = path.at(4.0)
    np.testing.assert_allclose(position, [2.0, 0.0, -3.0])
    np.testing.assert_allclose(velocity, [0.5, 0.0, 0.0])
    position, velocity = path.at(30.0)
    np.testing.assert_allclose(position, [10.0, 0.0, -3.0])
    np.testing.assert_allclose(velocity, 0.0)
