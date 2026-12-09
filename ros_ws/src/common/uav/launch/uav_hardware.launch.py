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
from pennair_vision.camera_config import load_yaml
from pydantic import ValidationError
from rclpy.expand_topic_name import expand_topic_name
from uav.vehicles.AirframeClass import PX4Airframe
from vehicle_common.launch_utils import (
    LaunchError,
    check_unknown_launch_args,
    get_logger,
    include_launch,
    is_truthy,
)
from vehicle_common.mission_loader import RuntimeMission, get_mission_path
from vehicle_common.utils import get_available_missions, pi_id

logger = get_logger("uav_hardware.launch")


class Args(StrEnum):
    """Maps constants to launch argument keyords"""

    MISSION = "mission"
    MISSION_PACKAGE = "mission_package"
    NS_ID = "ns_id"
    AIRFRAME = "airframe"
    CAMERA_CONFIG = "camera_config"
    MODEL_CONFIG = "model_config"
    FLIGHT_BAG = "flight_bag"
    ENABLE_ULOG = "ulog"
    MAVPROXY = "mavproxy"
    PEERS = "peers"
    CHECK_DDS = "check_dds"


def pi_mavlink_uart() -> str:
    """The Pi UART wired to the flight controller's MAVLink port, on GPIO12/13.

    Those pins are UART5 on a Pi 4 and UART4 on a Pi 5. image/build.sh enables both.
    """
    model_file = Path("/proc/device-tree/model")
    model = model_file.read_text() if model_file.exists() else ""
    is_pi5 = "Raspberry Pi 5" in model or "Compute Module 5" in model
    return "/dev/ttyAMA4" if is_pi5 else "/dev/ttyAMA5"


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
    camera_config = config[Args.CAMERA_CONFIG]
    model_config = config[Args.MODEL_CONFIG]

    enable_ulog = is_truthy(config[Args.ENABLE_ULOG])
    enable_mavproxy = is_truthy(config[Args.MAVPROXY])

    # PRINTING HEADER
    # logger.debug(f"ENV VAR DETECTED: PENNAIR_PX4_PATH={PENNAIR_PX4_PATH}")
    logger.debug("LAUNCH PARAMS")
    logger.debug(f"Mission:             {mission}")
    logger.debug(f"Vehicle Namespace:   {vehicle_ns}")
    logger.debug(f"ROS Domain:          {pi if pi is not None else 'unchanged'}")
    logger.debug(f"PX4 Airframe:        {airframe}")
    logger.debug(f"Enable ULOG:         {enable_ulog}")
    logger.debug(f"Forward to QGC:      {enable_mavproxy}")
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
    # --dev /dev/ttyAMA0 is the Pi UART used for the XRCE-DDS connection.
    middleware = ExecuteProcess(
        cmd=["MicroXRCEAgent", "serial", "--dev", "/dev/ttyAMA0", "-b", "921600"],
        output="screen",
        name="MicroXRCEAgent",
    )
    actions: list[Action] = []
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

    # launch vision if camera config is provided
    if camera_config:
        actions.append(
            # allows vision launch to inherit uav namespace
            GroupAction(
                [
                    PushROSNamespace(vehicle_ns),
                    include_launch(
                        "pennair_vision",
                        "vision.launch.py",
                        launch_arguments={
                            "camera_config": camera_config,
                            "model_config": model_config,
                            "record_topics": "[]",  # let hardware launch handle rosbag
                        },
                    ),
                ]
            )
        )

    # rosbag fmu topics and vision topics
    if is_truthy(config[Args.FLIGHT_BAG]):
        topic_names = [f"/{vehicle_ns}/fmu/.+"]  # all topics starting with /uav_{id}/fmu/
        if camera_config:
            config_directory = Path(get_package_share_directory("pennair_vision")) / "config"
            run = load_yaml(camera_config, config_directory / "camera")
            recording = run.get("recording", {})
            if recording.get("enabled") is True:
                for topic in recording.get("topics") or []:
                    full_topic = expand_topic_name(topic, "vision_recorder", f"/{vehicle_ns}")
                    topic_names.append(re.escape(full_topic))

        topic_regex = f"^({'|'.join(topic_names)})$"  # OR operation
        bag_output = Path.home() / "bags" / f"flight_{vehicle_ns}_{datetime.now():%Y%m%d_%H%M%S_%f}"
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

    mavlink_uart = pi_mavlink_uart()
    # one process owns the MAVLink UART and the flags select its UDP destinations
    if enable_mavproxy or enable_ulog:
        mavproxy_cmd = [
            "mavproxy.py",
            f"--master={mavlink_uart}",
            "--baudrate=921600",
            "--non-interactive",
            "--default-modules=output",
            # Disable mavproxy sending gcs heartbeat by itself
            "--heartbeat-rate=0",
            "--nowait",
        ]
        if enable_mavproxy:
            mavproxy_cmd.append("--out=udp:10.10.0.254:14550")
        if enable_ulog:
            mavproxy_cmd.append("--out=udp:127.0.0.1:14551")

        mavproxy = ExecuteProcess(
            cmd=mavproxy_cmd,
            # Keep the MAVLink UART available for LOGGING_STOP while the logger handles Ctrl+C.
            prefix="/usr/bin/env --block-signal=INT" if enable_ulog else None,
            output="screen",
            name="mavproxy",
        )
        actions.append(mavproxy)

        if enable_ulog:

            def stop_proxy_after_logger(_event, context):
                if context.is_shutdown or not enable_mavproxy:
                    context.emit_event_sync(
                        SignalProcess(
                            signal_number=signal.SIGTERM, process_matcher=matches_action(mavproxy)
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
                    "udpin:127.0.0.1:14551",
                    "-o",
                    str(ulog_dir),
                ],
                output="screen",
                name="ulog_logger",
                on_exit=stop_proxy_after_logger,
            )
            actions.append(ulog_logger)

    if pi is None or not is_truthy(config[Args.CHECK_DDS]):
        return actions

    # TODO: move this check to pi agent

    # Sets PX4's DDS namespace and domain to this drone's, rebooting PX4 if they changed.
    # Everything else starts only if that works: with the wrong settings, our nodes
    # wouldn't find PX4's topics. It also needs the MAVLink UART to itself, before mavproxy.
    px4_dds_params = ExecuteProcess(
        cmd=[
            "/usr/bin/python3",
            "-u",
            str(Path(get_package_share_directory("uav")) / "scripts" / "px4_dds_params.py"),
            mavlink_uart,
            "--ns-idx",
            str(ns_id),
            "--domain",
            str(pi),
        ],
        output="screen",
        name="px4_dds_params",
    )

    def after_check(event, _context):
        if event.returncode == 0:
            return actions
        return [Shutdown(reason="PX4's DDS settings couldn't be set. See px4_dds_params above.")]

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
                Args.CAMERA_CONFIG,
                default_value="",
                description="Vision configuration name or YAML path to enable the camera.",
            ),
            DeclareLaunchArgument(
                Args.MODEL_CONFIG,
                default_value="",
                description="Model preset (e.g. yolo_ncnn_640) or parameter YAML path.",
            ),
            DeclareLaunchArgument(
                Args.FLIGHT_BAG,
                default_value="false",
                description="Record this vehicle's PX4 topics and the selected vision preset's recording topics.",
            ),
            DeclareLaunchArgument(
                Args.ENABLE_ULOG,
                default_value="false",
                description="Record PX4 ULog over the MAVLink UART; starts MAVProxy.",
            ),
            DeclareLaunchArgument(
                Args.MAVPROXY,
                default_value="true",
                description="Forward MAVLink to QGC at 10.10.0.254:14550.",
            ),
            DeclareLaunchArgument(
                Args.PEERS,
                default_value="",
                description="Other drones' numbers for the Zenoh bridge to connect to, e.g. 4,6. Only needed if the drones don't find each other on the mesh.",
            ),
            DeclareLaunchArgument(
                Args.CHECK_DDS,
                default_value="false",
                description="Check and update PX4's DDS settings before starting on a Pi.",
            ),
            OpaqueFunction(function=launch_setup),
        ]
    )
