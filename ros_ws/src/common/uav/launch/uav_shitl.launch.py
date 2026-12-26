import logging
from pathlib import Path
from typing import Annotated, Self

from launch import Action, LaunchContext, LaunchDescription
from launch.actions import OpaqueFunction
from pydantic import Field, PositiveInt, model_validator
from uav.vehicles.AirframeClass import PX4Airframe
from vehicle_common.launch_utils import Choices, LaunchModel, get_logger
from vehicle_common.utils import get_available_missions

AIRFRAME_CHOICES = [
    value
    for airframe in PX4Airframe.get_flying()
    for value in (airframe.alias, airframe.model, str(airframe.id))
    if value
]


class UavShitlArgs(LaunchModel):
    mission: str = Field(description="Mission to run")
    mission_package: str = Field(default="uav", description="Package of installed mission")
    ns_id: PositiveInt = Field(default=1, description="Namespace ID of uav. e.g. uav_{id}")
    airframe: Annotated[str, Choices(*AIRFRAME_CHOICES)] = Field(
        default="quadcopter", description="Airframe to launch"
    )
    px4_sitl: bool = Field(
        default=True,
        description="Run PX4 in SITL mode. If false, tries to run PX4 in HITL over USB-C serial",
    )
    ros_hitl: bool = Field(
        default=True, description="Run ROS stack on Pi hardware. If false, runs ROS stack in SITL"
    )
    world: str = Field(default="default", description="Simulation world to run")
    headless: bool = Field(default=False, description="Run without simulator GUI")
    debug: bool = Field(default=False, description="Run with verbose debug output")

    @model_validator(mode="after")
    def validate_mission(self) -> Self:
        if self.mission in get_available_missions(self.mission_package):
            return self

        path = Path(self.mission).expanduser().resolve()
        if not path.is_file() or path.suffix != ".yaml":
            raise ValueError(f"Invalid mission name or YAML path: {self.mission}")

        return self


def launch_setup(context: LaunchContext) -> list[Action]:
    print("Launch setup!")
    launch_args = UavShitlArgs.from_context(context)
    logger = get_logger("uav_shitl.launch", logging.DEBUG)

    logger.debug(f"\nLaunch arguments:\n{launch_args}")

    # TODO:

    return []


def generate_launch_description():
    return LaunchDescription(
        [
            *UavShitlArgs.declare_arguments(),
            OpaqueFunction(function=launch_setup),
        ]
    )
