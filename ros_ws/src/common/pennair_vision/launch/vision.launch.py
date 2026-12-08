import ast
from datetime import datetime
from enum import StrEnum
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import Action, LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch_ros.actions import ComposableNodeContainer, Node
from launch_ros.descriptions import ComposableNode
from pennair_vision.run_config import (
    CameraConfig,
    load_camera_config,
    load_run_config,
    resolve_camera_parameters,
)
from vehicle_common.launch_utils import check_unknown_launch_args, get_logger, is_truthy

logger = get_logger("vision.launch")

# sentinel meaning "let camera_ros detect this from the sensor rather than forcing a value"
AUTO = "auto"


class Args(StrEnum):
    """Maps constants to launch argument keyords"""

    NODE_NAME = "node_name"
    DEBUG_LOGS = "debug_logs"
    DEBUG_IMAGE_RATE = "debug_image_rate"
    CAMERA_TOPIC = "camera_topic"
    PLUGINS = "plugins"
    SIM = "sim"
    CAMERA_FORMAT = "camera_format"
    CAMERA_WIDTH = "camera_width"
    CAMERA_HEIGHT = "camera_height"
    CAMERA_ORIENTATION = "camera_orientation"
    RECORD_TOPICS = "record_topics"
    RUN_CONFIG = "run_config"


def launch_setup(context) -> list[Action]:
    config = context.launch_configurations  # dict containing declared launch arguments
    check_unknown_launch_args(Args, config, logger)  # warn for unknown args

    node_name = config[Args.NODE_NAME]
    sim: bool = is_truthy(config[Args.SIM])
    debug_logs: bool = is_truthy(config[Args.DEBUG_LOGS])
    config_directory = Path(get_package_share_directory("pennair_vision")) / "config"
    run = (
        load_run_config(config[Args.RUN_CONFIG], config_directory)
        if config[Args.RUN_CONFIG]
        else None
    )

    # Explicit launch arguments override YAML. Empty argument defaults leave the
    # file's values intact, including an explicitly empty plugin or topic list.
    vision_params = dict(run.vision.parameters) if run else {}
    plugins = list(run.vision.plugins) if run else []
    if config[Args.PLUGINS]:
        plugins = parse_string_list(config[Args.PLUGINS], Args.PLUGINS)
    camera_topic = config[Args.CAMERA_TOPIC] or vision_params.get(
        "camera_topic", "camera/image_raw"
    )
    vision_params["camera_topic"] = camera_topic
    vision_params["plugins"] = plugins
    if config[Args.DEBUG_IMAGE_RATE]:
        vision_params["debug_image_rate"] = float(config[Args.DEBUG_IMAGE_RATE])

    record_topics = list(run.recording.topics) if run and run.recording.enabled else []
    if config[Args.RECORD_TOPICS]:
        record_topics = parse_string_list(config[Args.RECORD_TOPICS], Args.RECORD_TOPICS)

    logger.info(f"Run configuration: {config[Args.RUN_CONFIG] or 'launch arguments'}")
    logger.info(f"Camera topic: {camera_topic}, plugins: {plugins}, recording: {record_topics}")

    composable_nodes = []
    if plugins:
        composable_nodes.append(
            ComposableNode(
                package="pennair_vision",
                plugin="pennair_vision::VisionManager",
                name=node_name,
                parameters=[vision_params],
                extra_arguments=[
                    {"use_intra_process_comms": True},
                ],
            )
        )
    if not sim:
        camera_params = camera_parameters(
            config, run.camera_config if run else None, config_directory
        )
        logger.info(f"Camera parameters: {camera_params}")
        # CameraSubscriber expects camera_info alongside the image topic.
        camera_info_topic = (
            camera_topic.rpartition("/")[0] + "/camera_info"
            if "/" in camera_topic
            else "camera_info"
        )
        composable_nodes.append(
            ComposableNode(
                package="camera_ros",
                plugin="camera::CameraNode",
                name="camera",
                parameters=[camera_params],
                remappings=[
                    ("~/image_raw", camera_topic),
                    ("~/image_raw/compressed", camera_topic + "/compressed"),
                    ("~/camera_info", camera_info_topic),
                ],
                extra_arguments=[
                    {"use_intra_process_comms": True},
                ],
            ),
        )

    # type hint stops type-checking error about actions containing both ComposableNodeContainer and Node
    actions: list[Action] = [
        ComposableNodeContainer(
            name="vision_container",
            namespace="",
            package="rclcpp_components",
            executable="component_container_mt",
            arguments=[
                "--ros-args",
                "--log-level",
                f"{node_name}:={'debug' if debug_logs else 'info'}",
            ],
            composable_node_descriptions=composable_nodes,
            output="screen",
        ),
    ]

    if record_topics:
        bag_output = str(Path.home() / "bags" / f"vision_{datetime.now():%Y%m%d_%H%M%S_%f}")

        rosbagger = Node(
            package="rosbag2_transport",
            executable="recorder",
            name="vision_recorder",
            output="screen",
            parameters=[
                {
                    "record.topics": record_topics,
                    "record.disable_keyboard_controls": True,
                    "storage.uri": bag_output,
                    "storage.storage_id": "mcap",
                }
            ],
        )
        actions.append(rosbagger)

    return actions


def parse_string_list(value: str, argument: str) -> list[str]:
    try:
        result = ast.literal_eval(value)
    except (ValueError, SyntaxError) as error:
        raise ValueError(f"{argument} must be a list of strings") from error
    if not isinstance(result, list) or not all(isinstance(item, str) for item in result):
        raise ValueError(f"{argument} must be a list of strings")
    return result


def camera_parameters(config, preset_path: Path | None, config_directory: Path) -> dict:
    """Resolve one preset, then apply the existing driver-level launch overrides."""
    parameters = {}
    if preset_path is not None:
        camera = load_camera_config(preset_path)
        preset = camera.model_dump()
        if config[Args.CAMERA_WIDTH] and config[Args.CAMERA_WIDTH] != AUTO:
            preset["output_width"] = int(config[Args.CAMERA_WIDTH])
        if config[Args.CAMERA_ORIENTATION]:
            preset["orientation"] = int(config[Args.CAMERA_ORIENTATION])
        parameters = resolve_camera_parameters(
            CameraConfig.model_validate(preset), config_directory / "camera_profiles.yaml"
        )

    # With no preset, preserve the driver's automatic configuration behavior.
    overrides = {
        "format": config[Args.CAMERA_FORMAT],
        "width": config[Args.CAMERA_WIDTH],
        "height": config[Args.CAMERA_HEIGHT],
        "orientation": config[Args.CAMERA_ORIENTATION],
    }
    for name, value in overrides.items():
        if value == AUTO:
            parameters.pop(name, None)
        elif value:
            parameters[name] = value if name == "format" else int(value)
    return parameters


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                Args.RUN_CONFIG,
                default_value="",
                description="Installed run name (e.g. camera_1280 or record_1280), or a run YAML path. Explicit launch arguments override its settings.",
            ),
            DeclareLaunchArgument(
                Args.NODE_NAME,
                default_value="vision_manager",
                description="Node name for the vision manager. Override to run multiple instances in one namespace.",
            ),
            DeclareLaunchArgument(
                Args.DEBUG_LOGS,
                default_value="false",
                description="if true, runs the vision manager at debug log level. otherwise info.",
                choices=["true", "false", "t", "f", "0", "1"],
            ),
            DeclareLaunchArgument(
                Args.DEBUG_IMAGE_RATE,
                default_value="",
                description="Maximum debug image rate per plugin in Hz; 0 means unlimited. Also limits processing when only debug has subscribers. Algorithm output subscribers always request full-speed processing. Independent of the debug log-level flag.",
            ),
            DeclareLaunchArgument(
                Args.CAMERA_TOPIC,
                default_value="",
                description="Image topic used by the vision manager and hardware camera driver. Relative names use the node namespace; names starting with / are absolute.",
            ),
            DeclareLaunchArgument(
                Args.PLUGINS,
                default_value="",
                description="list of VisionPlugin names to load, as a python list literal, e.g. \"['AprilTagPlugin']\"",
            ),
            DeclareLaunchArgument(
                Args.SIM,
                default_value="false",
                description="if true, camera frames are expected from the Gazebo bridge. if false, launches the camera_ros driver for a real camera.",
                choices=["true", "false", "t", "f", "0", "1"],
            ),
            DeclareLaunchArgument(
                Args.CAMERA_FORMAT,
                default_value="",
                description=f'pixel format for the camera_ros driver, e.g. YUYV, RGB888, BGR888. "{AUTO}" lets the driver pick the sensor default. ignored when sim is true.',
            ),
            DeclareLaunchArgument(
                Args.CAMERA_WIDTH,
                default_value="",
                description=f'Camera output width in pixels. Overrides the preset and recalculates its proportional height. "{AUTO}" lets the driver pick. Ignored when sim is true.',
            ),
            DeclareLaunchArgument(
                Args.CAMERA_HEIGHT,
                default_value="",
                description=f'Camera output height override. Changing the aspect ratio can crop the image. "{AUTO}" lets the driver pick. Ignored when sim is true.',
            ),
            DeclareLaunchArgument(
                Args.CAMERA_ORIENTATION,
                default_value="",
                description="clockwise rotation applied to the camera image, in degrees. set this to match how the camera is physically mounted. ignored when sim is true.",
                choices=["", "0", "90", "180", "270"],
            ),
            DeclareLaunchArgument(
                Args.RECORD_TOPICS,
                default_value="",
                description="List of topics to record in a rosbag",
            ),
            OpaqueFunction(function=launch_setup),
        ]
    )
