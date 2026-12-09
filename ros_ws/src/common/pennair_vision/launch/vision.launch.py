import ast
from datetime import datetime
from enum import StrEnum
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import Action, LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch_ros.actions import ComposableNodeContainer, Node
from launch_ros.descriptions import ComposableNode
from pennair_vision.camera_config import load_camera_config, resolve_camera_parameters
from vehicle_common.launch_utils import check_unknown_launch_args, get_logger, is_truthy

logger = get_logger("vision.launch")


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
    PARAMS_FILE = "params_file"
    CAMERA_CONFIG = "camera_config"


def launch_setup(context) -> list[Action]:
    config = context.launch_configurations  # dict containing declared launch arguments
    check_unknown_launch_args(Args, config, logger)  # warn for unknown args

    node_name = config[Args.NODE_NAME]
    sim: bool = is_truthy(config[Args.SIM])
    debug_logs: bool = is_truthy(config[Args.DEBUG_LOGS])
    config_directory = Path(get_package_share_directory("pennair_vision")) / "config"
    camera_config = config[Args.CAMERA_CONFIG]
    run = load_camera_config(camera_config, config_directory) if camera_config else {}

    vision = run.get("vision", {})
    plugins_arg = config[Args.PLUGINS].strip()
    plugins = ast.literal_eval(plugins_arg) if plugins_arg else vision.get("plugins", [])
    camera_topic = config[Args.CAMERA_TOPIC]

    recording = run.get("recording", {})
    record_topics = []
    record_topics_arg = config[Args.RECORD_TOPICS].strip()
    params_file = config[Args.PARAMS_FILE].strip()
    if record_topics_arg:
        record_topics = ast.literal_eval(record_topics_arg)
    elif recording.get("enabled") is True:
        record_topics = recording.get("topics", [])

    composable_nodes = []
    debug_rate_label = "n/a"
    if plugins:
        vision_params = dict(vision.get("parameters", {}))
        vision_params["camera_topic"] = camera_topic
        vision_params["plugins"] = plugins
        if config[Args.DEBUG_IMAGE_RATE]:
            vision_params["debug_image_rate"] = float(config[Args.DEBUG_IMAGE_RATE])
        # VisionManager defaults to 5 Hz in vision_manager_params.schema.yaml.
        debug_rate = vision_params.get("debug_image_rate", 5.0)
        debug_rate_label = "unthrottled" if debug_rate == 0.0 else f"{debug_rate} Hz"
        composable_nodes.append(
            ComposableNode(
                package="pennair_vision",
                plugin="pennair_vision::VisionManager",
                name=node_name,
                parameters=[
                    vision_params, 
                    # plugin parameters (e.g. yolo_mine_detector.*); applied last so they win
                    *([params_file] if params_file else []),
                ],
                extra_arguments=[
                    {"use_intra_process_comms": True},
                ],
            )
        )

    logger.info(
        f"Camera configuration: {camera_config or 'launch arguments'} | "
        f"Camera topic: {camera_topic} | Plugins: {plugins} | "
        f"Debug image rate: {debug_rate_label} | Recording: {record_topics}"
    )

    if not sim:
        # CameraSubscriber expects camera_info alongside the image topic.
        camera_prefix, separator, _ = camera_topic.rpartition("/")
        camera_info_topic = f"{camera_prefix}{separator}camera_info"
        camera = run["camera"] if camera_config else None
        camera_params = camera_parameters(config, camera, config_directory)
        logger.info(f"Camera parameters: {camera_params}")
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
    actions: list[Action] = []
    # Start the container only when it has components to load.
    if composable_nodes:
        actions.append(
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
            )
        )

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


def camera_parameters(config, preset: dict | None, config_directory: Path) -> dict:
    parameters = preset.copy() if preset is not None else {}
    width = config[Args.CAMERA_WIDTH]
    if width:
        width_key = "output_width" if preset is not None else "width"
        parameters[width_key] = int(width)
    orientation = config[Args.CAMERA_ORIENTATION]
    if orientation:
        parameters["orientation"] = int(orientation)

    # Derive preset height from width and orientation.
    if preset is not None:
        parameters = resolve_camera_parameters(
            parameters, config_directory / "camera_profiles.yaml"
        )

    height = config[Args.CAMERA_HEIGHT]
    if height:
        parameters["height"] = int(height)
    pixel_format = config[Args.CAMERA_FORMAT]
    if pixel_format:
        parameters["format"] = pixel_format
    return parameters


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                Args.CAMERA_CONFIG,
                default_value="",
                description="Installed camera configuration name or YAML path.",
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
                description="Per-plugin debug image rate in Hz (0 for unlimited).",
            ),
            DeclareLaunchArgument(
                Args.CAMERA_TOPIC,
                default_value="camera/image_raw",
                description="Camera image topic (relative to the node namespace unless it starts with /).",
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
                description="Camera pixel format, e.g. YUYV, RGB888, BGR888. Omit to use the YAML or driver default.",
            ),
            DeclareLaunchArgument(
                Args.CAMERA_WIDTH,
                default_value="",
                description=(
                    "Output width in pixels. Omit for the preset or driver default. "
                    "Without a preset, set both dimensions for a manual size."
                ),
            ),
            DeclareLaunchArgument(
                Args.CAMERA_HEIGHT,
                default_value="",
                description="Output height in pixels. Omit for the proportional preset height or driver default.",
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
                description='Override the recording topic list ("[]" disables recording).',
            ),
            DeclareLaunchArgument(
                Args.PARAMS_FILE,
                default_value="",
                description="Optional ROS parameter YAML for the vision manager and its plugins, e.g. config/yolo_mine_detector.example.yaml. Empty means none.",
            ),
            OpaqueFunction(function=launch_setup),
        ]
    )
