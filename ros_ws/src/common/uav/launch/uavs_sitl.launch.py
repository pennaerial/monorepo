import logging
from enum import StrEnum

from launch import Action, LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    OpaqueFunction,
)
from vehicle_common.launch_utils import (
    check_unknown_launch_args,
    get_logger,
    include_launch,
    is_truthy,
)


class Args(StrEnum):
    """Maps constants to launch argument keyords"""

    NUM_UAVS = "num_uavs"
    MISSION = "mission"
    MISSION_PACKAGE = "mission_package"
    AIRFRAME = "airframe"
    WORLD = "world"
    SPACING = "spacing"
    POSES = "poses"
    AUTO_LAUNCH = "auto_launch"
    HEADLESS = "headless"
    DEBUG = "debug"


def launch_setup(context) -> list[Action]:
    config = context.launch_configurations  # dict containing declared launch arguments
    debug: str = config[Args.DEBUG]
    logger = get_logger("uavs_sitl.launch", logging.DEBUG if is_truthy(debug) else logging.INFO)
    check_unknown_launch_args(Args, config, logger)  # warn for unknown args

    num_uavs = int(config[Args.NUM_UAVS])
    spacing = float(config[Args.SPACING])
    world = config[Args.WORLD]
    headless: str = config[Args.HEADLESS]

    # One mission for every UAV, or a comma-separated list with one mission per UAV
    missions = config[Args.MISSION].split(",")
    if len(missions) == 1:
        missions *= num_uavs
    if len(missions) != num_uavs:
        raise ValueError(f"Got {len(missions)} missions for {num_uavs} UAVs")

    # Optional spawn points "x,y;x,y;..." in Gazebo (x east, y north), one per UAV, instead of a line
    poses = [p.strip() for p in config[Args.POSES].split(";") if p.strip()]
    if poses and len(poses) != num_uavs:
        raise ValueError(f"Got {len(poses)} poses for {num_uavs} UAVs")

    actions: list[Action] = [
        include_launch(
            "sim",
            "sim2.launch.py",
            launch_arguments={"world": world, "headless": headless, "debug": debug},
        ),
        # One agent serves every PX4 instance
        ExecuteProcess(
            cmd=["MicroXRCEAgent", "udp4", "-p", "8888"],
            output="screen",
            name="MicroXRCEAgent",
        ),
    ]

    for i in range(num_uavs):
        actions.append(
            include_launch(
                "uav",
                "uav_sitl.launch.py",
                launch_arguments={
                    "ns_id": str(i),
                    "mission": missions[i].strip(),
                    "mission_package": config[Args.MISSION_PACKAGE],
                    "airframe": config[Args.AIRFRAME],
                    "world": world,
                    "model_pose": poses[i] if poses else f"{i * spacing},0",
                    "auto_launch": config[Args.AUTO_LAUNCH],
                    "standalone": "false",
                    "run_mw": "false",
                    "launch_sim": "false",
                    "headless": headless,
                    "debug": debug,
                },
            )
        )

    logger.info(f"Launching {num_uavs} UAVs in world '{world}'")
    return actions


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                Args.NUM_UAVS,
                default_value="4",
                description="Number of UAVs to launch. They get namespaces uav_0 to uav_<n-1>.",
            ),
            DeclareLaunchArgument(
                Args.MISSION,
                default_value="basic",
                description="Mission for every UAV, or a comma-separated list with one per UAV (uav_0 first). "
                "Each UAV's LOCAL frame starts at its own spawn point.",
            ),
            DeclareLaunchArgument(
                Args.MISSION_PACKAGE,
                default_value="uav",
                description="Package the missions are installed in, e.g. uav or iarc_flight.",
            ),
            DeclareLaunchArgument(
                Args.AIRFRAME,
                default_value="quadcopter",
                description="UAV airframe to load. Run 'ros2 run pennair_cli pennair airframe ls' to see all available airframes.",
            ),
            DeclareLaunchArgument(
                Args.WORLD,
                default_value="default",
                description="Gazebo world shared by all UAVs.",
            ),
            DeclareLaunchArgument(
                Args.SPACING,
                default_value="5.0",
                description="Distance in meters between spawn points, along the Gazebo x axis.",
            ),
            DeclareLaunchArgument(
                Args.POSES,
                default_value="",
                description="Spawn points 'x,y;x,y;...' in Gazebo (x east, y north), one per UAV. "
                "Empty spawns them in a line, spacing apart.",
            ),
            DeclareLaunchArgument(
                Args.AUTO_LAUNCH,
                default_value="true",
                description="If true, each UAV starts its mission as soon as it is ready. If false, "
                "start them with each UAV's mode_manager/start_mission service, e.g. all at once.",
                choices=["true", "false", "t", "f", "0", "1"],
            ),
            DeclareLaunchArgument(
                Args.HEADLESS,
                default_value="false",
                description="If true, runs gz server in headless mode (no GUI).",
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
