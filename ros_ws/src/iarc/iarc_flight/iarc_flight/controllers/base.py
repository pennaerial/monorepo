from abc import ABC, abstractmethod
from collections.abc import Sequence

import numpy as np

from iarc_flight.trajectories.base import Trajectory, TrajectoryPoint


class Controller(ABC):
    """Turns the drone state and a trajectory into the setpoint sent to PX4."""

    @abstractmethod
    def step(
        self,
        state: np.ndarray,
        trajectory: Trajectory,
        t: float,
        *,
        drones: Sequence[np.ndarray] = (),
    ) -> TrajectoryPoint:
        """State is [x, y, z, vx, vy, vz] in local NED, t is seconds into the trajectory.
        Drones is a list of other drones' predicted positions (the brief's q_preds), one (3, N+1)
        array per drone, column k at time t + k * dt, in this drone's local NED frame. Empty
        means none. Controllers that can't avoid other drones (everything except CBF-MPC) ignore it."""
