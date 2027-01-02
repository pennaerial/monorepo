from typing import Annotated

from pydantic import Field

from iarc_flight.trajectories.base import Trajectory, TrajectoryConfigBase, TrajectoryPoint
from iarc_flight.trajectories.circle import CircleConfig
from iarc_flight.trajectories.min_snap import MinSnapConfig

TrajectoryConfig = Annotated[CircleConfig | MinSnapConfig, Field(discriminator="type")]

__all__ = [
    "CircleConfig",
    "MinSnapConfig",
    "Trajectory",
    "TrajectoryConfig",
    "TrajectoryConfigBase",
    "TrajectoryPoint",
]
