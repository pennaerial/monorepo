import logging
import subprocess
from enum import StrEnum
from pathlib import Path

from launch import Action, LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    OpaqueFunction,
    Shutdown,
)
from launch_ros.actions import Node
from pydantic import ValidationError
from uav.hitl import pi_address, pi_command, pi_domain, px4_agent_ip
from uav.utils import vehicle_camera_map
from uav.vehicles.AirframeClass import PX4Airframe
from vehicle_common.env import require_env
from vehicle_common.launch_utils import (
    LaunchError,
    check_unknown_launch_args,
    get_logger,
    include_launch,
    is_truthy,
    mission_trace,
    trace_argument,
)
from vehicle_common.mission_loader import RuntimeMission, get_mission_path
from vehicle_common.utils import get_available_missions

logger = get_logger("uav_sitl.launch")
PENNAIR_PX4_PATH = require_env("PENNAIR_PX4_PATH")


class Args(StrEnum):
    """Maps constants to launch argument keyords"""

    MISSION = "mission"
    MISSION_PACKAGE = "mission_package"
    NS_ID = "ns_id"
    AIRFRAME = "airframe"
    WORLD = "world"
    MODEL_POSE = "model_pose"
    RUN_MW = "run_mw"
    RUN_PI_AGENT = "run_pi_agent"
    AUTO_LAUNCH = "auto_launch"
    HITL = "hitl"
    LAUNCH_SIM = "launch_sim"
    STANDALONE = "standalone"
    HEADLESS = "headless"
    DEBUG = "debug"
    TRACE = "trace"


def px4_sitl_action(
    autostart_id: int,
    vehicle_ns: str,  # e.g. uav_0
    instance_id: int,
    world: str,
    model_pose: str,
    sim_model: str = "x500",  # TOOD: Make uav_sitl know whether or not to auto spawn a model
    agent_ip: str = "127.0.0.1",
    ros_domain_id: int | None = None,  # None keeps the laptop's ROS_DOMAIN_ID
) -> Action:
    env_export = {
        # "PX4_GZ_MODEL_NAME": vehicle_ns,
        "PX4_SIM_MODEL": sim_model,
        "PX4_GZ_WORLD": world,
        "PX4_GZ_MODEL_POSE": model_pose,
        "PX4_GZ_STANDALONE": "1",
        "PX4_SYS_AUTOSTART": str(autostart_id),
        "PX4_UXRCE_DDS_NS": vehicle_ns,
        # Localhost-only DDS participant. The default one can take over PX4's 1 s setup timeout when several UAVs start
        # at once, leaving a UAV with no ROS topics
        "PX4_PARAM_UXRCE_DDS_PTCFG": "1",
        # PX4 saves parameters between runs, so set this even when it's the default
        "PX4_PARAM_UXRCE_DDS_AG_IP": px4_agent_ip(agent_ip),
    }
    if ros_domain_id is not None:
        env_export["ROS_DOMAIN_ID"] = str(ros_domain_id)

    return ExecuteProcess(
        # -i gives each PX4 instance its own ports, MAVLink system id and rootfs/<id> dir
        cmd=["./build/px4_sitl_default/bin/px4", "-i", str(instance_id)],
        cwd=PENNAIR_PX4_PATH,
        output="screen",
        name=f"{vehicle_ns}_px4_sitl",
        additional_env=env_export,  # type: ignore (dict[str, str] works instead of SomeSubstitutionsType)
        log_cmd=True,
    )


def launch_setup(context) -> list[Action]:
    config = context.launch_configurations  # dict containing declared launch arguments
    debug: str = config[Args.DEBUG]
    auto_launch: str = config[Args.AUTO_LAUNCH]
    logger = get_logger("uav_sitl.launch", logging.DEBUG if is_truthy(debug) else logging.INFO)
    check_unknown_launch_args(Args, config, logger)  # warn for unknown args

    mission: str = config[Args.MISSION]  # validate mission
    mission_package: str = config[Args.MISSION_PACKAGE]
    if mission not in get_available_missions(mission_package):
        logger.warning( f"{mission} is not an installed mission. Using filepath as fallback...")  # fmt: skip
        mission_path = Path(mission).expanduser().resolve()
        if not mission_path.is_file() or mission_path.suffix != ".yaml":
            raise LaunchError(f"{mission} is not installed or a valid path to a mission yaml file")
    else:
        mission_path = get_mission_path(mission, mission_package)
    try:
        _ = RuntimeMission.load_from_path(mission_path)  # run this step only for mission validation
    except ValidationError as e:
        logger.info(f"PYDANTIC RUNTIME MISSION VALIDATION ERROR: {e}")
        raise LaunchError(f"Make sure {mission} is a valid mission file")

    try:
        airframe: PX4Airframe = PX4Airframe.lookup_airframe(config[Args.AIRFRAME])
    except KeyError:
        raise LaunchError(f"Airframe: {config[Args.AIRFRAME]} is not valid. Use --show-args to see list of valid airframes")  # fmt: skip

    ns_id = int(config[Args.NS_ID])
    vehicle_ns = f"uav_{ns_id}"
    world = config[Args.WORLD]
    model_pose = config[Args.MODEL_POSE]
    standalone: bool = is_truthy(config[Args.STANDALONE])
    run_mw: bool = standalone or is_truthy(config[Args.RUN_MW])
    launch_sim: bool = standalone or is_truthy(config[Args.LAUNCH_SIM])
    headless: str = config[Args.HEADLESS]
    hitl: str = config[Args.HITL]  # Pi that runs the mission, empty for the laptop
    agent_ip, ros_domain_id = "127.0.0.1", None
    if hitl:
        try:
            ros_domain_id = pi_domain(hitl)
            agent_ip = pi_address(hitl)
        except (ValueError, subprocess.SubprocessError) as e:
            raise LaunchError(f"hitl:={hitl}: {e}")
        if config[Args.TRACE] != "0":
            logger.warning("trace only covers the laptop, not the mission on the Pi")

    # PRINTING HEADER
    logger.debug(f"ENV VAR DETECTED: PENNAIR_PX4_PATH={PENNAIR_PX4_PATH}")
    logger.debug("LAUNCH PARAMS")
    logger.debug(f"Mission:             {mission}")
    logger.debug(f"Vehicle Namespace:   {vehicle_ns}")
    logger.debug(f"PX4 Airframe:        {airframe}")
    logger.debug(f"Sim World:           {world}")
    logger.debug(f"Model Pose:          {model_pose}")
    logger.debug(f"Standalone Mode:     {standalone}")
    logger.debug(f"HITL Pi:             {f'{hitl} ({agent_ip})' if hitl else 'none'}")
    logger.debug(f"Middleware:          {run_mw}")
    logger.debug(f"Pi Agent:            {config[Args.RUN_PI_AGENT]}")
    logger.debug(f"Launch Sim:          {launch_sim}")
    logger.debug(f"Headless Mode:       {headless}")
    logger.debug(f"Debug Mode:          {debug}")
    logger.debug(f"Vehicle Camera Map:  {vehicle_camera_map}")

    ## create actions
    actions = mission_trace(config[Args.TRACE])

    mode_manager = Node(
        executable="uav_mission",
        package="uav",
        name="mode_manager",
        namespace=vehicle_ns,
        parameters=[
            {
                "mode_map": str(mission_path),
                "vehicle_name": vehicle_ns,
                "vehicle_class": airframe.airframe_class.name,
                "auto_launch": is_truthy(auto_launch),
            }
        ],
        output="screen",
        arguments=[
            "--ros-args",
            "--log-level",
            "info",
            "--log-level",  # only set mode_manager log level to debug, to avoid rcl debug message bloat
            f"{vehicle_ns}.mode_manager:={'debug' if is_truthy(debug) else 'info'}",
        ],
    )

    middleware_cmd = ["MicroXRCEAgent", "udp4", "-p", "8888"]

    # if not debug set Agent verbosity level to 3 to reduce log bloat in sim
    if not is_truthy(debug):
        middleware_cmd.extend(["-v", "3"])

    middleware = ExecuteProcess(
        cmd=middleware_cmd,
        output="screen",
        name="MicroXRCEAgent",
    )

    px4_sitl = px4_sitl_action(
        airframe.id,
        vehicle_ns,
        ns_id,
        world,
        model_pose,
        sim_model=airframe.model,
        agent_ip=agent_ip,
        ros_domain_id=ros_domain_id,
    )
    include_sim_launch = include_launch(
        "sim",
        "sim2.launch.py",
        launch_arguments={
            "world": world,
            "headless": headless,
            "debug": debug,
        },
    )

    vehicle_name = airframe.model
    if vehicle_camera_map.get(vehicle_name, False):
        # PX4 names the spawned model <model>_<instance id>
        vehicle_name_ns = f"{vehicle_name}_{ns_id}"

        gz_image_topic = (
            f"/world/{world}/model/{vehicle_name_ns}/link/camera_link/sensor/camera/image"
        )
        gz_info_topic = (
            f"/world/{world}/model/{vehicle_name_ns}/link/camera_link/sensor/camera/camera_info"
        )

        camera_bridge = Node(
            package="ros_gz_bridge",
            executable="parameter_bridge",
            arguments=[
                f"{gz_image_topic}@sensor_msgs/msg/Image[gz.msgs.Image",
                f"{gz_info_topic}@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo",
            ],
            remappings=[
                (gz_image_topic, f"/{vehicle_ns}/camera"),
                (gz_info_topic, f"/{vehicle_ns}/camera_info"),
            ],
            output="screen",
            name=f"{vehicle_ns}_camera_bridge",
        )
        actions.append(camera_bridge)
        logger.debug(f"Camera bridge launched for '{vehicle_ns}' on topic: /{vehicle_ns}/camera")
    else:
        logger.debug(f"Vehicle model '{vehicle_name}' has no camera. Skipping camera bridge.")

    if hitl:
        # The Pi runs both the mission and the middleware
        actions.append(
            ExecuteProcess(
                cmd=pi_command(
                    hitl,
                    mission_path,
                    vehicle_ns,
                    airframe.airframe_class.name,
                    auto_launch=is_truthy(auto_launch),
                    debug=is_truthy(debug),
                ),
                output="screen",
                name=f"{vehicle_ns}_pi",
                on_exit=Shutdown(reason=f"The mission on Pi {hitl} exited"),
            )
        )
    else:
        actions.append(mode_manager)
        actions.extend([middleware] if run_mw else [])
    if is_truthy(config[Args.RUN_PI_AGENT]):
        agent_binary = Path(require_env("PENNAIR_MONOREPO_PATH")) / "rust/target/debug/agent"
        actions.append(
            ExecuteProcess(
                cmd=[str(agent_binary)],
                output="screen",
                name=f"{vehicle_ns}_agent",
                additional_env={
                    "AGENT_NS_ID": str(ns_id),
                    "AGENT_PORT": str(8766 + ns_id),
                },
            )
        )
    actions.append(px4_sitl)
    actions.extend([include_sim_launch] if launch_sim else [])
    return actions


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                Args.MISSION,
                default_value="basic",
                description="Name of the mission to load. Run 'ros2 run pennair_cli pennair mission <mission_package>' to see the available missions.",
            ),
            DeclareLaunchArgument(
                Args.MISSION_PACKAGE,
                default_value="uav",
                description="Package the mission is installed in, e.g. uav or iarc_flight.",
            ),
            DeclareLaunchArgument(
                Args.NS_ID,
                default_value="0",
                description="Integer namespace id for the vehicle. An id of 0 makes the namespace uav_0. Correponds to the ROS node namespace, PX4 SITL namespace and PX4 instance id",
            ),
            DeclareLaunchArgument(
                Args.AIRFRAME,
                default_value="quadcopter",
                description="UAV airframe to load. Run 'ros2 run pennair_cli pennair airframe ls' to see all available airframes.",
            ),
            DeclareLaunchArgument(
                Args.WORLD,
                default_value="default",
                description="name of the simulation world that this uav instance belongs to. If standalone=true, then it launches this world using sim package.",
            ),
            DeclareLaunchArgument(
                Args.MODEL_POSE,
                default_value="",
                description="Spawn pose in the Gazebo world as x,y or x,y,z,roll,pitch,yaw. Empty uses the model's default pose.",
            ),
            DeclareLaunchArgument(
                Args.RUN_MW,
                default_value="false",
                description="if this or standalone is true, runs the MicroXRCEAgent middleware to bridge ROS to PX4 SITL",
                choices=["true", "false", "t", "f", "0", "1"],
            ),
            DeclareLaunchArgument(
                Args.RUN_PI_AGENT,
                default_value="false",
                description="If true, runs the Rust Pi agent from rust/target/debug/agent.",
                choices=["true", "false", "t", "f", "0", "1"],
            ),
            DeclareLaunchArgument(
                Args.AUTO_LAUNCH,
                default_value="true",
                description="If true, attempts to auto start mode manager control loop once all preflight conditions have passed",
                choices=["true", "false", "t", "f", "0", "1"],
            ),
            DeclareLaunchArgument(
                Args.HITL,
                default_value="",
                description="Pi to run the mission and MicroXRCEAgent on, as an ssh alias from 'pennair ssh-config', e.g. 9 or 9usb. PX4 and Gazebo stay on this machine. Empty runs everything here.",
            ),
            DeclareLaunchArgument(
                Args.LAUNCH_SIM,
                default_value="true",
                description="if this or standalone is true, runs sim.launch.py to launch gazebo with the specified world argument",
                choices=["true", "false", "t", "f", "0", "1"],
            ),
            DeclareLaunchArgument(
                Args.STANDALONE,
                default_value="true",
                description="if true, runs all necessary standalone components, like middleware, sim, etc",
                choices=["true", "false", "t", "f", "0", "1"],
            ),
            DeclareLaunchArgument(
                Args.HEADLESS,
                default_value="false",
                description="If true, runs gz server in headless mode (no GUI). Only applies when standalone/launch_sim is true.",
                choices=["true", "false", "t", "f", "0", "1"],
            ),
            DeclareLaunchArgument(
                Args.DEBUG,
                default_value="false",
                description="If true, sets the launch logger's log level to DEBUG.",
                choices=["true", "false", "t", "f", "0", "1"],
            ),
            trace_argument(Args.TRACE),
            OpaqueFunction(function=launch_setup),
        ]
    )
