"""Runs the payload's AprilTag camera localization against the SITL payload controller.

Pipeline:
    Gazebo payload camera -> ros_gz_bridge -> pennair_vision AprilTagPlugin (/cv/result)
    -> apriltag_localizer (/camera_position) -> MicroXRCEAgent -> payload firmware DDS reader

Build the firmware first with `make linux` in payload_controller. With run_payload:=true this
launch also starts Gazebo, spawns the payload_pwm model and runs the payload SITL binary.
payload_pwm is the model the firmware's SITL motor and encoder drivers are written for (force
commands on front_left/right_wheel_joint). payload_controller/scripts/sim.sh only spawns models
that have a model.sdf, and payload_pwm is a URDF, so this launch does those steps itself.
"""

import os
from enum import StrEnum
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import Action, LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch_ros.actions import Node
from vehicle_common.launch_utils import (
    LaunchError,
    check_unknown_launch_args,
    get_logger,
    include_launch,
    is_truthy,
)

logger = get_logger("payload_camera_sitl.launch")

# gz-models model the firmware's SITL motor/encoder drivers can drive.
PAYLOAD_MODEL = "payload_pwm"
# Gazebo entity name; the firmware finds it through GZ_MODEL (also sitl::SimConfig's default).
PAYLOAD_ENTITY = "payload_0"
# The payload firmware's XRCE-DDS client connects to this UDP port (see DDS/dds_client.cpp).
AGENT_PORT = "7777"

# Waits for the world, spawns the payload, then replaces itself with the firmware SITL binary.
# Mirrors the spawn-and-run part of payload_controller/scripts/sim.sh. Gazebo takes several
# seconds to come up, so the agent is listening before the firmware opens its session.
SPAWN_AND_RUN_SITL = r"""
for _ in $(seq 60); do
  gz service -l 2>/dev/null | grep -qx "/world/$WORLD/create" && break
  sleep 1
done
gz service -l 2>/dev/null | grep -qx "/world/$WORLD/create" || {
  echo "gz world '$WORLD' did not come up" >&2
  exit 1
}
echo "Spawning $MODEL_FILE as $NAME"
gz service -s "/world/$WORLD/create" --reqtype gz.msgs.EntityFactory --reptype gz.msgs.Boolean \
  --timeout 5000 --req "sdf_filename: \"$MODEL_FILE\", name: \"$NAME\", pose: {position: {z: 0.1}}" \
  || exit 1
exec env GZ_MODEL="$NAME" GZ_WORLD="$WORLD" "$ELF"
"""


class Args(StrEnum):
    """Maps constants to launch argument keywords"""

    WORLD = "world"
    RUN_PAYLOAD = "run_payload"
    HEADLESS = "headless"


def payload_sim_actions(world: str, headless: bool) -> list[Action]:
    """Gazebo plus the payload_pwm spawn and firmware SITL binary."""
    pc_path = os.environ.get("PENNAIR_PAYLOAD_CONTROLLER_PATH")
    if not pc_path:
        raise LaunchError(
            "PENNAIR_PAYLOAD_CONTROLLER_PATH is not set; source monorepo/dev_env.sh or pass "
            "run_payload:=false"
        )
    gz_models = Path(os.environ.get("PENNAIR_GZ_MODELS_PATH", Path(pc_path).parent / "gz-models"))
    elf = Path(pc_path) / "build" / "linux" / "payload_controller.elf"
    world_sdf = gz_models / "worlds" / f"{world}.sdf"
    model_file = gz_models / "models" / PAYLOAD_MODEL / "model.urdf"
    if world == "payload_aircraft":
        aircraft = gz_models / "models" / "advanced_aircraft"
        files = ["wrapped_frame.stl", "wrapped_film.stl"]
        files.extend(f"tag_{i}{suffix}.stl" for i in range(20, 28) for suffix in ("", "_ink"))
        for filename in files:
            if not (aircraft / "meshes" / filename).is_file():
                raise LaunchError(
                    f"Missing {filename}. Run uv run {aircraft / 'wrap_tags.py'} "
                    '"Wrapped airframe.step" before launching.'
                )
    for path, hint in (
        (elf, "run `make linux` in payload_controller first"),
        (world_sdf, "no world with that name in gz-models/worlds"),
        (model_file, "payload model missing from gz-models/models"),
    ):
        if not path.is_file():
            raise LaunchError(f"{path} not found: {hint}")

    resource_path = os.pathsep.join(
        p
        for p in (
            str(gz_models / "models"),
            str(gz_models / "worlds"),
            os.environ.get("GZ_SIM_RESOURCE_PATH", ""),
        )
        if p
    )
    gz_env = {
        "GZ_SIM_RESOURCE_PATH": resource_path,
        # World sdfs don't declare their own systems; physics, sensors and the
        # /world/<world>/create spawn service all come from this server config.
        "GZ_SIM_SERVER_CONFIG_PATH": str(gz_models / "server.config"),
    }
    gz_cmd = ["gz", "sim", "-r", str(world_sdf)]
    if headless:
        gz_cmd += ["-s", "--headless-rendering"]
        gz_env["LIBGL_ALWAYS_SOFTWARE"] = "1"  # camera sensors still render, on the CPU
    else:
        # Same window renderer as sim2.launch.py; ogre2's window fails in UTM VMs. Only the GUI
        # changes: camera sensors keep server.config's render engine.
        gz_cmd += ["--render-engine-gui", "ogre"]

    gazebo = ExecuteProcess(cmd=gz_cmd, additional_env=gz_env, output="screen", name="gz_sim")
    payload_sitl = ExecuteProcess(
        cmd=["bash", "-c", SPAWN_AND_RUN_SITL],
        additional_env={
            **gz_env,
            "WORLD": world,
            "NAME": PAYLOAD_ENTITY,
            "MODEL_FILE": str(model_file),
            "ELF": str(elf),
        },
        output="screen",
        name="payload_sitl",
    )
    return [gazebo, payload_sitl]


def launch_setup(context) -> list[Action]:
    config = context.launch_configurations
    check_unknown_launch_args(Args, config, logger)

    world = config[Args.WORLD]
    run_payload = is_truthy(config[Args.RUN_PAYLOAD])
    headless = is_truthy(config[Args.HEADLESS])

    camera_topic = f"/{PAYLOAD_ENTITY}/camera/image_raw"
    # image_transport's CameraSubscriber looks for camera_info next to the image topic.
    camera_info_topic = f"/{PAYLOAD_ENTITY}/camera/camera_info"

    logger.debug("LAUNCH PARAMS")
    logger.debug(f"Sim World:           {world}")
    logger.debug(f"Run Payload SITL:    {run_payload}")
    logger.debug(f"Headless Mode:       {headless}")
    logger.debug(f"Camera Topic:        {camera_topic}")

    actions: list[Action] = []

    # Bridges the payload firmware's DDS topics into ROS 2 (and back).
    xrce_agent = ExecuteProcess(
        cmd=["MicroXRCEAgent", "udp4", "-p", AGENT_PORT],
        output="screen",
        name="MicroXRCEAgent",
    )
    actions.append(xrce_agent)

    gz_camera_prefix = f"/world/{world}/model/{PAYLOAD_ENTITY}/link/camera_link/sensor/camera"
    gz_image_topic = f"{gz_camera_prefix}/image"
    gz_info_topic = f"{gz_camera_prefix}/camera_info"
    camera_bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        name=f"{PAYLOAD_ENTITY}_camera_bridge",
        arguments=[
            f"{gz_image_topic}@sensor_msgs/msg/Image[gz.msgs.Image",
            f"{gz_info_topic}@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo",
        ],
        remappings=[
            (gz_image_topic, camera_topic),
            (gz_info_topic, camera_info_topic),
        ],
        output="screen",
    )
    actions.append(camera_bridge)

    vision = include_launch(
        "pennair_vision",
        "vision.launch.py",
        launch_arguments={
            "sim": "true",
            "camera_topic": camera_topic,
            "plugins": "['pennair_vision::AprilTagPlugin']",
        },
    )
    actions.append(vision)

    map_name = "aircraft_apriltag_map.yaml" if world == "payload_aircraft" else "apriltag_map.yaml"
    tag_map = Path(get_package_share_directory("payload")) / "config" / map_name
    localizer = Node(
        package="payload",
        executable="apriltag_localizer",
        name="apriltag_localizer",
        parameters=[{"tag_map": str(tag_map)}],
        output="screen",
    )
    actions.append(localizer)

    if run_payload:
        actions.extend(payload_sim_actions(world, headless))

    return actions


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                Args.WORLD,
                default_value="payload_apriltags",
                description="Use payload_aircraft for the landed aircraft or payload_apriltags "
                "for the circular camera test. The tag map follows the selected world.",
            ),
            DeclareLaunchArgument(
                Args.RUN_PAYLOAD,
                default_value="true",
                description="If true, also start Gazebo, spawn payload_pwm as payload_0 and run "
                "the payload SITL binary. Set false to run them yourself, after this launch so "
                "the agent is up.",
                choices=["true", "false", "t", "f", "0", "1"],
            ),
            DeclareLaunchArgument(
                Args.HEADLESS,
                default_value="false",
                description="Run Gazebo without its graphical interface (only with run_payload).",
                choices=["true", "false", "t", "f", "0", "1"],
            ),
            OpaqueFunction(function=launch_setup),
        ]
    )
