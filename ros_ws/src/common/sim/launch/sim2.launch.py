import logging
import os
from enum import StrEnum
from pathlib import Path

from launch import Action, LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    OpaqueFunction,
    SetEnvironmentVariable,
)
from launch.substitutions import EnvironmentVariable
from launch_ros.actions import Node
from sim.simulation_params import SimulationParams
from vehicle_common.env import prepend_env_path, require_env
from vehicle_common.launch_utils import (
    get_logger,
    is_truthy,
)

logger = get_logger("sim.launch")

PENNAIR_GZ_MODELS_PATH = require_env("PENNAIR_GZ_MODELS_PATH")
PENNAIR_PX4_PATH = require_env("PENNAIR_PX4_PATH")

# setup GZ environment variables
GZ_SIM_RESOURCE_PATH = Path(PENNAIR_GZ_MODELS_PATH) / "models"
# prepend to avoid overwriting existing values
GZ_SIM_RESOURCE_PATH = prepend_env_path("GZ_SIM_RESOURCE_PATH", str(GZ_SIM_RESOURCE_PATH))
GZ_SIM_SERVER_CONFIG_PATH = Path(PENNAIR_GZ_MODELS_PATH) / "server.config"

# .so plugins include: libOpticalFlowSystem.so, libGstCameraSystem.so, etc.
GZ_SIM_SYSTEM_PLUGIN_PATH = Path(PENNAIR_PX4_PATH) / "build" / "px4_sitl_default" / "src" / "modules" / "simulation" / "gz_plugins"  # fmt: skip
GZ_SIM_SYSTEM_PLUGIN_PATH = prepend_env_path("GZ_SIM_SYSTEM_PLUGIN_PATH", str(GZ_SIM_SYSTEM_PLUGIN_PATH))  # fmt: skip

GZ_WORLDS_PATH = Path(PENNAIR_GZ_MODELS_PATH) / "worlds"  # directory where world.sdf files are

logger.debug(f"ENV VAR DETECTED: PENNAIR_GZ_MODELS_PATH={PENNAIR_GZ_MODELS_PATH}")
logger.debug(f"ENV VAR DETECTED: PENNAIR_PX4_PATH={PENNAIR_PX4_PATH}")
logger.debug(f"GZ_SIM_RESOURCE_PATH={GZ_SIM_RESOURCE_PATH}")
logger.debug(f"GZ_SIM_SERVER_CONFIG_PATH={GZ_SIM_SERVER_CONFIG_PATH}")
logger.debug(f"GZ_SIM_SYSTEM_PLUGIN_PATH={GZ_SIM_SYSTEM_PLUGIN_PATH}")


class Args(StrEnum):
    """Maps constants to launch argument keyords"""

    WORLD = "world"
    STAGE = "stage"
    HEADLESS = "headless"
    DEBUG = "debug"


def gz_sim_command(world: str, headless: bool) -> list[str]:
    world_path = GZ_WORLDS_PATH / f"{world}.sdf"
    cmd = ["gz", "sim", "--render-engine", "ogre", "-r", str(world_path)]
    if headless:
        cmd.extend(["-s", "--headless-rendering"])  # add flags for gz headless mode
    return cmd


def launch_setup(context) -> list[Action]:
    config = context.launch_configurations  # dict containing declared launch arguments

    headless: bool = is_truthy(config[Args.HEADLESS])
    world: str = config[Args.WORLD]
    stage: str = config[Args.STAGE]
    debug: str = config[Args.DEBUG]

    logger = get_logger("sim.launch", logging.DEBUG if is_truthy(debug) else logging.INFO)

    gz_env = {
        "GZ_SIM_RESOURCE_PATH": GZ_SIM_RESOURCE_PATH,
        "GZ_SIM_SERVER_CONFIG_PATH": GZ_SIM_SERVER_CONFIG_PATH,
        "GZ_SIM_SYSTEM_PLUGIN_PATH": GZ_SIM_SYSTEM_PLUGIN_PATH,
    }
    # TODO: These need to be documented
    if headless:  # what do these env vars do?
        gz_env["LIBGL_ALWAYS_SOFTWARE"] = os.environ.get("LIBGL_ALWAYS_SOFTWARE", "1")
        gz_env["QT_QPA_PLATFORM"] = "offscreen"
    else:
        # Avoid inherited OpenCV Qt paths and Gazebo's Wayland rendering issues.
        gz_env["QT_QPA_PLATFORM_PLUGIN_PATH"] = ""
        gz_env["QT_QPA_FONTDIR"] = ""
        gz_env["QT_QPA_PLATFORM"] = "xcb"

    actions = []

    gz_sim = ExecuteProcess(
        cmd=gz_sim_command(world, headless),
        output="screen",
        name="gz_sim",
        additional_env=gz_env,  # type: ignore (dict[str, str] works instead of SomeSubstitutionsType)
    )

    actions.append(gz_sim)

    # Simulation time is shared by every ROS node using use_sim_time = True
    clock_bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        arguments=["/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock"],
        output="screen",
        name="clock_bridge",
    )
    actions.append(clock_bridge)
    logger.info(f"Launching world: {world}")
    try:
        simulation_params = SimulationParams.load_from_stage(world, stage)
    except FileNotFoundError:
        # no configuration exists, so don't launch world node or any gz world bridges
        logger.warning(f"No configuration found for {{ world: {world}, stage: {stage} }}. Not launching a world node")  # fmt: skip
        return actions

    # run world node processes if valid world configuration exists
    node_name = simulation_params.world.node
    world_node = Node(
        package="sim",
        executable=node_name,
        parameters=[
            {
                "world": world,
                "stage": stage,
            }
        ],
        output="screen",
        name=node_name,
    )
    actions.append(world_node)
    logger.info(f"Launching world node: {node_name}")

    spawn_entity_bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        arguments=[f"/world/{world}/create@ros_gz_interfaces/srv/SpawnEntity"],
        output="screen",
        name="spawn_entity_bridge",
    )
    actions.append(spawn_entity_bridge)
    logger.info("Launching entity bridge")

    # srv call to automatically trigger world generation fmt: off
    generate_world_srv = ExecuteProcess(
        cmd=["ros2", "service", "call", f"/{node_name}/generate_world", "std_srvs/srv/Trigger"],
        output="log",
        name="generate_world_service",
    )
    # fmt: on

    actions.append(generate_world_srv)

    return actions


def generate_launch_description():
    return LaunchDescription(
        [
            # Keep local discovery off VPN interfaces; allow an explicit LAN IP.
            SetEnvironmentVariable(
                "GZ_IP", EnvironmentVariable("GZ_IP", default_value="127.0.0.1")
            ),
            DeclareLaunchArgument(
                Args.WORLD,
                default_value="default",
                description="simulation world for gz to load. Looks under {PENNAIR_GZ_MODELS_PATH}/worlds/{world}.sdf\n\tRun `ros2 run pennair_cli pennair world ls` to see all available worlds.",
            ),
            DeclareLaunchArgument(
                Args.STAGE,
                default_value="base",
                description="Stage name for the specified world. Only applies if there is a world node for the world and if a world <stage> configuration is defined",
            ),
            DeclareLaunchArgument(
                Args.HEADLESS,
                default_value="false",
                description="If true, runs gz server in headless mode (no GUI)",
                choices=["true", "false", "t", "f", "0", "1"],
            ),
            DeclareLaunchArgument(
                Args.DEBUG,
                default_value="false",
                description="If true, sets the launch logger's log level to DEBUG.",
                choices=["true", "false", "t", "f", "0", "1"],
            ),
            OpaqueFunction(function=launch_setup),
        ]
    )
