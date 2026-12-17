from abc import ABC, abstractmethod
from collections.abc import Sequence
from dataclasses import dataclass

import numpy as np

from iarc_flight.trajectories.base import Trajectory, TrajectoryPoint


@dataclass(frozen=True)
class DronePrediction:
    """Another drone's predicted path and how far off it may be, in this drone's local NED."""

    q: np.ndarray  # (3, N+1) predicted positions, column k at time t + k * dt
    err_h: float  # m, horizontal error of its position relative to us (its GPS and ours)
    err_v: float  # m, vertical error of the same
    age: float  # s, how old its last message is


class Controller(ABC):
    """Turns the drone state and a trajectory into the setpoint sent to PX4."""

    @abstractmethod
    def step(
        self,
        state: np.ndarray,
        trajectory: Trajectory,
        t: float,
        *,
        drones: Sequence[DronePrediction] = (),
    ) -> TrajectoryPoint:
        """State is [x, y, z, vx, vy, vz] in local NED, t is seconds into the trajectory.
        Drones is the other drones' predictions (the brief's q_preds), one DronePrediction per
        drone. Empty means none. Controllers that can't avoid other drones (everything except CBF-MPC) ignore it."""
