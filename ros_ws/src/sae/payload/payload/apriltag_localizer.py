"""Turns AprilTag detections into the payload's world position.

Subscribes to the vision plugin's AprilTagArray (tag poses in the camera optical frame), looks
each tag up in a map of known world poses, and publishes where the payload's base_link origin
(where its IMU sits) must be in the world as a geometry_msgs/Vector3. The payload firmware
reads that topic over DDS and feeds it to its EKF. The camera's mount offset is removed here, so
the EKF's CAMERA_OFFSET_FROM_IMU stays zero.
"""

import math
from pathlib import Path

import numpy as np
import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Vector3
from pennair_vision.msg import AprilTag, AprilTagArray
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

# Tags closer than this all count as this close when weighting, so one very near tag cannot
# completely drown out the others.
MIN_WEIGHT_DISTANCE_M = 0.25

# Camera optical frame (x right, y down, z forward) expressed in camera_link (x forward, z up).
CAMERA_LINK_FROM_OPTICAL = np.array(
    [
        [0.0, 0.0, 1.0],
        [-1.0, 0.0, 0.0],
        [0.0, -1.0, 0.0],
    ]
)


def quaternion_to_matrix(x: float, y: float, z: float, w: float) -> np.ndarray:
    """Rotation matrix for a (not necessarily normalized) quaternion."""
    norm = math.sqrt(x * x + y * y + z * z + w * w)
    if norm == 0.0:
        raise ValueError("zero-length quaternion")
    x, y, z, w = x / norm, y / norm, z / norm, w / norm
    return np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
        ]
    )


def upright_tag_rotation(yaw: float) -> np.ndarray:
    """World-from-tag rotation for an upright tag whose printed face points along `yaw`.

    The AprilTag library's tag frame has x to the right and y down as seen by someone facing
    the tag, and z pointing into the tag (away from that viewer).
    """
    c, s = math.cos(yaw), math.sin(yaw)
    x_axis = [-s, c, 0.0]  # viewer's right
    y_axis = [0.0, 0.0, -1.0]  # down
    z_axis = [-c, -s, 0.0]  # into the tag
    return np.column_stack([x_axis, y_axis, z_axis])


class TagPose:
    """Known world pose of one tag."""

    def __init__(self, position: np.ndarray, rotation: np.ndarray):
        self.position = position
        self.rotation = rotation


def load_tag_map(path: Path) -> tuple[str, float, dict[int, TagPose]]:
    """Reads the tag map YAML; returns (family, tag size in metres, poses by tag id)."""
    with open(path) as f:
        data = yaml.safe_load(f)

    family = str(data["family"])
    size_m = float(data["size_m"])
    tags: dict[int, TagPose] = {}
    for entry in data["tags"]:
        tag_id = int(entry["id"])
        if tag_id in tags:
            raise ValueError(f"tag id {tag_id} is listed twice in {path}")
        position = np.array([float(entry["x"]), float(entry["y"]), float(entry["z"])])
        rotation = (
            quaternion_to_matrix(*entry["orientation_xyzw"])
            if "orientation_xyzw" in entry
            else upright_tag_rotation(float(entry["yaw"]))
        )
        tags[tag_id] = TagPose(position, rotation)
    return family, size_m, tags


class AprilTagLocalizer(Node):
    def __init__(self):
        super().__init__("apriltag_localizer")

        default_map = Path(get_package_share_directory("payload")) / "config" / "apriltag_map.yaml"
        self.declare_parameter("tag_map", str(default_map))
        self.declare_parameter("detections_topic", "/cv/result")
        self.declare_parameter("output_topic", "/camera_position")
        # Size the vision plugin assumes when estimating tag poses; distances are rescaled from
        # this to the map's size_m.
        self.declare_parameter("plugin_tag_size_m", 0.165)
        # camera_link origin relative to base_link in the body frame (x forward, z up), matching
        # camera_joint in gz-models/models/payload_pwm. camera_link is not rotated on the body.
        self.declare_parameter("camera_offset_m", [0.058, 0.0, 0.050])
        self.declare_parameter("max_range_m", 4.0)
        self.declare_parameter("max_hamming", 0)
        self.declare_parameter("min_decision_margin", 30.0)

        tag_map = Path(self.get_parameter("tag_map").value)
        self.family, size_m, self.tags = load_tag_map(tag_map)
        self.distance_scale = size_m / float(self.get_parameter("plugin_tag_size_m").value)
        self.camera_offset = np.array(
            [float(v) for v in self.get_parameter("camera_offset_m").value], dtype=float
        )
        if self.camera_offset.shape != (3,):
            raise ValueError("camera_offset_m must have exactly 3 values")
        self.max_range_m = float(self.get_parameter("max_range_m").value)
        self.max_hamming = int(self.get_parameter("max_hamming").value)
        self.min_decision_margin = float(self.get_parameter("min_decision_margin").value)

        detections_topic = str(self.get_parameter("detections_topic").value)
        output_topic = str(self.get_parameter("output_topic").value)
        # Plain Vector3, the type the payload firmware already builds. PointStamped is avoided
        # because the payload's DDS code generator (microxrceddsgen) rejects its `point` field for
        # differing from its type name `Point` only in case.
        self.publisher = self.create_publisher(Vector3, output_topic, 10)
        self.subscription = self.create_subscription(
            AprilTagArray, detections_topic, self.on_detections, 10
        )

        self.get_logger().info(
            f"Loaded {len(self.tags)} {self.family} tags (size {size_m} m) from {tag_map}; "
            f"{detections_topic} -> {output_topic}"
        )

    def payload_position_from_tag(self, tag: AprilTag) -> tuple[np.ndarray, float] | None:
        """World position of base_link implied by one detection, and the tag distance."""
        if not tag.pose_valid or tag.family != self.family:
            return None
        if tag.hamming > self.max_hamming or tag.decision_margin < self.min_decision_margin:
            return None
        known = self.tags.get(tag.id)
        if known is None:
            self.get_logger().warning(
                f"Saw tag {tag.id}, which is not in the tag map", throttle_duration_sec=5.0
            )
            return None

        p = tag.pose.position
        tag_in_camera = self.distance_scale * np.array([p.x, p.y, p.z])
        distance = float(np.linalg.norm(tag_in_camera))
        if not math.isfinite(distance) or distance > self.max_range_m:
            return None

        q = tag.pose.orientation
        try:
            camera_from_tag = quaternion_to_matrix(q.x, q.y, q.z, q.w)
        except ValueError:
            return None

        # A tag point maps into the camera as p_cam = R_ct p_tag + t_ct, so the camera origin
        # sits at p_tag = -R_ct^T t_ct, which the known tag pose carries into the world.
        world_from_camera = known.rotation @ camera_from_tag.T
        camera_in_world = known.position - world_from_camera @ tag_in_camera

        # Step back from the camera to base_link along the body axes the tag implies.
        world_from_body = world_from_camera @ CAMERA_LINK_FROM_OPTICAL.T
        payload_in_world = camera_in_world - world_from_body @ self.camera_offset
        if not np.all(np.isfinite(payload_in_world)):
            return None
        return payload_in_world, distance

    def on_detections(self, msg: AprilTagArray) -> None:
        estimates = []
        weights = []
        for tag in msg.detections:
            result = self.payload_position_from_tag(tag)
            if result is None:
                continue
            position, distance = result
            estimates.append(position)
            # Pose error grows with distance, so nearer tags count more.
            weights.append(1.0 / max(distance, MIN_WEIGHT_DISTANCE_M) ** 2)

        if not estimates:
            return

        payload_in_world = np.average(np.array(estimates), axis=0, weights=np.array(weights))

        out = Vector3()
        out.x, out.y, out.z = (float(v) for v in payload_in_world)
        self.publisher.publish(out)

        self.get_logger().info(
            f"Payload world XYZ [m]: [{out.x:.3f}, {out.y:.3f}, {out.z:.3f}] "
            f"from {len(estimates)} tag(s)",
            throttle_duration_sec=2.0,
        )


def main(args=None) -> None:
    rclpy.init(args=args)
    node = None
    try:
        node = AprilTagLocalizer()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
