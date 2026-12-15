from datetime import datetime
from enum import StrEnum
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import Action, LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch_ros.actions import ComposableNodeContainer, Node
from launch_ros.descriptions import ComposableNode
from pennair_vision.vision_loader import VisionConfig, get_vision_config_path, resolve_camera_params
from vehicle_common.launch_utils import check_unknown_launch_args, get_logger, is_truthy

logger = get_logger("vision.launch")


class Args(StrEnum):
    """Maps constants to launch argument keywords"""

    NODE_NAME = "node_name"
    DEBUG_LOGS = "debug_logs"
    CAMERA_TOPIC = "camera_topic"
    SIM = "sim"
    RECORD = "record"
    VISION_CONFIG = "vision_config"
    CAM_ID = "cam_id"


def launch_setup(context) -> list[Action]:
    config = context.launch_configurations  # dict containing declared launch arguments
    check_unknown_launch_args(Args, config, logger)  # warn for unknown args

    node_name = config[Args.NODE_NAME]
    sim: bool = is_truthy(config[Args.SIM])
    debug_logs: bool = is_truthy(config[Args.DEBUG_LOGS])
    camera_topic = config[Args.CAMERA_TOPIC]
    config_directory = Path(get_package_share_directory("pennair_vision")) / "config"
    vision_config = config[Args.VISION_CONFIG]
    if vision_config:
        vision_path = get_vision_config_path(vision_config, config_directory)
        vision = VisionConfig.load_from_path(vision_path, require_camera=not sim)
    else:
        vision = VisionConfig()

    record_topics = vision.record_topics if is_truthy(config[Args.RECORD]) else []

    composable_nodes = []
    if vision.plugins:
        composable_nodes.append(
            ComposableNode(
                package="pennair_vision",
                plugin="pennair_vision::VisionManager",
                name=node_name,
                parameters=[
                    {
                        "camera_topic": camera_topic,
                        "plugin_names": list(vision.plugins),
                        "plugins": {
                            name: plugin.model_dump() for name, plugin in vision.plugins.items()
                        },
                    }
                ],
                extra_arguments=[
                    {"use_intra_process_comms": True},
                ],
            )
        )

    logger.info(
        f"Vision configuration: {vision_config or 'driver defaults'} | "
        f"Camera topic: {camera_topic} | Plugins: {list(vision.plugins)} | Recording: {record_topics}"
    )

    if not sim:
        camera_params = {}
        if vision.camera is not None:
            cam_id = int(config[Args.CAM_ID])
            camera_params = resolve_camera_params(vision.camera, config_directory, cam_id)

        # CameraSubscriber expects camera_info alongside the image topic.
        camera_prefix, separator, _ = camera_topic.rpartition("/")
        camera_info_topic = f"{camera_prefix}{separator}camera_info"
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
        now = datetime.now()
        bag_dir = Path.home() / ".pennair" / now.date().isoformat()
        bag_output = bag_dir / f"vision_{now:%Y%m%d_%H%M%S_%f}"
        logger.info(f"Vision bag: {bag_output}")
        actions.append(
            Node(
                package="rosbag2_transport",
                executable="recorder",
                name="vision_recorder",
                output="screen",
                parameters=[
                    {
                        "record.topics": record_topics,
                        "record.disable_keyboard_controls": True,
                        "storage.uri": str(bag_output),
                        "storage.storage_id": "mcap",
                    }
                ],
            )
        )

    return actions


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                Args.VISION_CONFIG,
                default_value="",
                description="Vision preset name (e.g. view_640) or YAML path. Omit for camera driver defaults.",
            ),
            DeclareLaunchArgument(
                Args.CAM_ID,
                default_value="1",
                description="Camera ID for hardware calibration lookup. Unique within camera sensor model.",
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
                Args.CAMERA_TOPIC,
                default_value="camera/image_raw",
                description="Camera image topic (relative to the node namespace unless it starts with /).",
            ),
            DeclareLaunchArgument(
                Args.SIM,
                default_value="false",
                description="if true, camera frames are expected from the Gazebo bridge. if false, launches the camera_ros driver for a real camera.",
                choices=["true", "false", "t", "f", "0", "1"],
            ),
            DeclareLaunchArgument(
                Args.RECORD,
                default_value="true",
                description="Start a standalone recorder if the vision config lists topics.",
                choices=["true", "false", "t", "f", "0", "1"],
            ),
            OpaqueFunction(function=launch_setup),
        ]
    )
