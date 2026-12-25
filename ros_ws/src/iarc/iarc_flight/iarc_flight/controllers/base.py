from abc import ABC, abstractmethod
from collections.abc import Sequence
from dataclasses import dataclass

import numpy as np
from pydantic import BaseModel, ConfigDict

from iarc_flight.trajectories.base import Trajectory, TrajectoryPoint


class ControllerConfigBase(BaseModel):
    """Base config for every TrackMode controller; forbids unknown mission YAML keys."""

    model_config = ConfigDict(extra="forbid")

    @property
    def supports_avoidance(self) -> bool:
        return False


@dataclass(frozen=True)
class DronePrediction:
    """Another drone's predicted path and how far off it may be, in this drone's local NED."""

    q: np.ndarray  # (3, N+1) predicted positions, column k at time t + k * dt
    err_h: float  # m, horizontal error of its position relative to us (its GPS and ours)
    err_v: float  # m, vertical error of the same
    age: float  # s, how old its last message is
    name: str = ""  # vehicle_name of the other drone
    yields: bool = False  # true when other drone is tracking with a higher ID and yields to us


class Controller(ABC):
    """Turns the drone state and a trajectory into the setpoint sent to PX4."""

    # (3, N+1) positions this controller plans to fly from now, a controller step apart.
    # None if the controller doesn't plan ahead or failed to solve on the last step.
    plan: np.ndarray | None = None
    # True if the last step fell back because the solver failed or the state was non-finite.
    failed: bool = False

    def reset(self) -> None:
        """Clear any per-run internal state before starting a new tracking run."""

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
        Drones is the other drones' predictions, one DronePrediction per drone (empty means none).
        Controllers that don't avoid other drones ignore it."""
