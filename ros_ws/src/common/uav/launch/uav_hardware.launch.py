import re
import shutil
import signal
from datetime import datetime
from enum import StrEnum
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import Action, LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    GroupAction,
    OpaqueFunction,
    RegisterEventHandler,
    SetEnvironmentVariable,
    Shutdown,
)
from launch.event_handlers import OnProcessExit
from launch.events import matches_action
from launch.events.process import SignalProcess
from launch_ros.actions import Node, PushROSNamespace
from pennair_vision.vision_loader import VisionConfig, get_vision_config_path
from pydantic import ValidationError
from rclpy.expand_topic_name import expand_topic_name
from uav.vehicles.AirframeClass import PX4Airframe
from vehicle_common.launch_utils import (
    LaunchError,
    TraceMode,
    check_unknown_launch_args,
    get_logger,
    include_launch,
    is_truthy,
    mission_trace,
    trace_argument,
)
from vehicle_common.mission_loader import RuntimeMission, get_mission_path
from vehicle_common.utils import get_available_missions, pi_id

logger = get_logger("uav_hardware.launch")

DDS_UART = "/dev/pennair-dds"
MAVLINK_UART = "/dev/pennair-mavlink"
ULOG_ENDPOINT = "127.0.0.1:14551"


class Args(StrEnum):
    """Maps constants to launch argument keywords"""

    MISSION = "mission"
    MISSION_PACKAGE = "mission_package"
    NS_ID = "ns_id"
    AIRFRAME = "airframe"
    VISION_CONFIG = "vision_config"
    CAM_ID = "cam_id"
    FLIGHT_BAG = "flight_bag"
    ENABLE_ULOG = "ulog"
    ENABLE_MAVLINK_ROUTER = "mavlink"
    PEERS = "peers"
    CHECK_DDS = "check_dds"
    TRACE = "trace"


def launch_setup(context) -> list[Action]:
    config = context.launch_configurations  # dict containing declared launch arguments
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

    pi = pi_id()  # 6 on air-06, None off a Pi
    # uav_6 on air-06 unless ns_id is given
    ns_id = int(config[Args.NS_ID]) if config[Args.NS_ID] else (pi if pi is not None else 0)
    vehicle_ns = f"uav_{ns_id}"

    enable_ulog = is_truthy(config[Args.ENABLE_ULOG])
    enable_mavlink_router = is_truthy(config[Args.ENABLE_MAVLINK_ROUTER])

    # PRINTING HEADER
    # logger.debug(f"ENV VAR DETECTED: PENNAIR_PX4_PATH={PENNAIR_PX4_PATH}")
    logger.debug("LAUNCH PARAMS")
    logger.debug(f"Mission:             {mission}")
    logger.debug(f"Vehicle Namespace:   {vehicle_ns}")
    logger.debug(f"ROS Domain:          {pi if pi is not None else 'unchanged'}")
    logger.debug(f"PX4 Airframe:        {airframe}")
    logger.debug(f"Enable ULOG:         {enable_ulog}")
    logger.debug(f"Forward to QGC:      {enable_mavlink_router}")
    ## create actions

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
                "auto_launch": False,
            }
        ],
        output="screen",
    )

    # -b 921600 = baud rate of UART connection
    middleware = ExecuteProcess(
        cmd=["MicroXRCEAgent", "serial", "--dev", DDS_UART, "-b", "921600"],
        output="screen",
        name="MicroXRCEAgent",
    )
    actions: list[Action] = mission_trace(config[Args.TRACE])
    # Cyclone DDS is required for ROS 2 services to pass through zenoh-bridge-ros2dds
    actions.append(SetEnvironmentVariable("RMW_IMPLEMENTATION", "rmw_cyclonedds_cpp"))
    if pi is not None:
        # The Pi's hostname gives the ROS domain: 6 on air-06.
        # Each drone gets its own domain, so DDS never crosses the mesh.
        # The bridge passes only the topics zenoh_bridge.json5 allows.
        actions.append(SetEnvironmentVariable("ROS_DOMAIN_ID", str(pi)))
        if shutil.which("zenoh-bridge-ros2dds"):
            bridge_config = (
                Path(get_package_share_directory("uav")) / "config" / "zenoh_bridge.json5"
            )
            cmd = ["zenoh-bridge-ros2dds", "-c", str(bridge_config), "-d", str(pi)]
            cmd += ["-l", "tcp/0.0.0.0:7447"]
            for peer in config[Args.PEERS].split(","):
                if peer.strip():
                    cmd += ["-e", f"tcp/10.10.0.{int(peer)}:7447"]
            actions.append(ExecuteProcess(cmd=cmd, output="screen", name="zenoh_bridge"))
        else:
            logger.warning("zenoh-bridge-ros2dds is not installed. Other drones won't see this one.")  # fmt: skip
    actions += [
        mode_manager,
        middleware,
    ]

    vision_config = config[Args.VISION_CONFIG]
    vision_record_topics: list[str] = []
    if vision_config:
        config_directory = Path(get_package_share_directory("pennair_vision")) / "config"
        vision_path = get_vision_config_path(vision_config, config_directory)
        vision_record_topics = VisionConfig.load_from_path(vision_path).record_topics
        actions.append(
            # allows vision launch to inherit uav namespace
            GroupAction(
                [
                    PushROSNamespace(vehicle_ns),
                    include_launch(
                        "pennair_vision",
                        "vision.launch.py",
                        launch_arguments={
                            "vision_config": str(vision_path),
                            "cam_id": config[Args.CAM_ID],
                            "record": "false",  # Hardware launch owns the flight bag
                        },
                    ),
                ]
            )
        )

    # rosbag fmu topics and vision topics
    if is_truthy(config[Args.FLIGHT_BAG]):
        topic_names = [f"/{vehicle_ns}/fmu/.+"]  # all topics starting with /uav_{id}/fmu/
        for topic in vision_record_topics:
            full_topic = expand_topic_name(topic, "vision_recorder", f"/{vehicle_ns}")
            topic_names.append(re.escape(full_topic))

        topic_regex = f"^({'|'.join(topic_names)})$"  # OR operation
        now = datetime.now()
        bag_dir = Path.home() / ".pennair" / now.date().isoformat()
        bag_output = bag_dir / f"flight_{vehicle_ns}_{now:%Y%m%d_%H%M%S_%f}"
        logger.info(f"Flight bag: {bag_output} | Topic filter: {topic_regex}")
        actions.append(
            Node(
                package="rosbag2_transport",
                executable="recorder",
                name="flight_recorder",
                output="screen",
                parameters=[
                    {
                        "record.regex": topic_regex,
                        "record.disable_keyboard_controls": True,
                        "storage.uri": str(bag_output),
                        "storage.storage_id": "mcap",
                    }
                ],
            )
        )

    # use mavlink router to route mavlink to QGC/Ulogger
    if enable_mavlink_router or enable_ulog:
        router_cmd = ["mavlink-routerd", "-t", "0"]  # disables default TCP server
        if enable_mavlink_router:
            router_cmd.extend(["-e", "10.10.0.254:14550"])  # ground station ip:udp_port on bat0
        if enable_ulog:
            router_cmd.extend(["-e", ULOG_ENDPOINT])
        router_cmd.append(f"{MAVLINK_UART}:921600")  # UART to FC with baud rate 921600

        router = ExecuteProcess(
            cmd=router_cmd,
            # Keep the MAVLink UART available for LOGGING_STOP while the logger handles Ctrl+C.
            prefix="/usr/bin/env --block-signal=INT" if enable_ulog else None,
            output="screen",
            name="mavlink-routerd",
        )
        actions.append(router)

        if enable_ulog:

            def stop_router_after_logger(_event, context):
                if context.is_shutdown or not enable_mavlink_router:
                    context.emit_event_sync(
                        SignalProcess(
                            signal_number=signal.SIGTERM, process_matcher=matches_action(router)
                        )
                    )

            ulog_script = (
                Path(get_package_share_directory("uav")) / "scripts" / "mavlink_ulog_streaming.py"
            )
            ulog_dir = Path.home() / "px4-logs"
            ulog_dir.mkdir(parents=True, exist_ok=True)
            ulog_logger = ExecuteProcess(
                cmd=[
                    "/usr/bin/python3",
                    "-u",
                    str(ulog_script),
                    f"udpin:{ULOG_ENDPOINT}",
                    "-o",
                    str(ulog_dir),
                ],
                output="screen",
                name="ulog_logger",
                on_exit=stop_router_after_logger,
            )
            actions.append(ulog_logger)

    if pi is None or not is_truthy(config[Args.CHECK_DDS]):
        return actions

    # TODO: move this check to pi agent

    # Check PX4's DDS namespace, DDS domain, and MAVLink ID, rebooting PX4 if they are different
    # Everything else starts only if that works: with the wrong settings, our nodes
    # wouldn't find PX4's topics. It also needs the MAVLink UART to itself before the router starts.
    px4_dds_params = ExecuteProcess(
        cmd=[
            "/usr/bin/python3",
            "-u",
            str(Path(get_package_share_directory("uav")) / "scripts" / "px4_dds_params.py"),
            MAVLINK_UART,
            "--ns-idx",
            str(ns_id),
            "--domain",
            str(pi),
            "--sys-id",
            str(pi),
        ],
        output="screen",
        name="px4_dds_params",
    )

    def after_check(event, _context):
        if event.returncode == 0:
            return actions
        return [Shutdown(reason="PX4 parameter check failed. See px4_dds_params above.")]

    return [
        px4_dds_params,
        RegisterEventHandler(OnProcessExit(target_action=px4_dds_params, on_exit=after_check)),
    ]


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
                default_value="",
                description=(
                    "Vehicle namespace ID. An explicit value overrides the Pi number for "
                    "the namespace only. For example, ns_id:=9 on air-06 uses uav_9 "
                    "in ROS domain 6. If omitted, the namespace ID defaults to the Pi "
                    "number, or 0 off a Pi."
                ),
            ),
            DeclareLaunchArgument(
                Args.AIRFRAME,
                default_value="quadcopter",
                description="UAV airframe to load. Run 'ros2 run pennair_cli pennair airframe ls' to see all available airframes.",
            ),
            DeclareLaunchArgument(
                Args.VISION_CONFIG,
                default_value="",
                description="Vision preset name (e.g. view_640) or YAML path. Omit to skip vision.",
            ),
            DeclareLaunchArgument(
                Args.CAM_ID,
                default_value="1",
                description="Calibration ID within the detected camera model. Ignored without vision_config.",
            ),
            DeclareLaunchArgument(
                Args.FLIGHT_BAG,
                default_value="false",
                description="Record this vehicle's PX4 topics and the selected vision preset's recording topics.",
            ),
            DeclareLaunchArgument(
                Args.ENABLE_ULOG,
                default_value="false",
                description="Record PX4 ULog through mavlink-routerd even if QGC forwarding is off.",
            ),
            DeclareLaunchArgument(
                Args.ENABLE_MAVLINK_ROUTER,
                default_value="false",
                description="Forward MAVLink to QGC at 10.10.0.254:14550 through mavlink-routerd.",
            ),
            DeclareLaunchArgument(
                Args.PEERS,
                default_value="",
                description="Other drones' numbers for the Zenoh bridge to connect to, e.g. 4,6. Only needed if the drones don't find each other on the mesh.",
            ),
            DeclareLaunchArgument(
                Args.CHECK_DDS,
                default_value="false",
                description="Check and update PX4's DDS settings and MAVLink system ID on a Pi.",
            ),
            trace_argument(Args.TRACE, default=TraceMode.ROS),
            OpaqueFunction(function=launch_setup),
        ]
    )
