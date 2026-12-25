from typing import Annotated

from pydantic import Field

from iarc_flight.controllers.base import Controller, ControllerConfigBase, DronePrediction
from iarc_flight.controllers.feedforward import FeedforwardConfig
from iarc_flight.controllers.mpc import MPCConfig
from iarc_flight.controllers.quick_mpc import QuickMPCConfig

ControllerConfig = Annotated[
    FeedforwardConfig | MPCConfig | QuickMPCConfig, Field(discriminator="type")
]

__all__ = [
    "Controller",
    "ControllerConfig",
    "ControllerConfigBase",
    "DronePrediction",
    "FeedforwardConfig",
    "MPCConfig",
    "QuickMPCConfig",
]
