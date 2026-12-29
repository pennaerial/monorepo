"""Camera calibration and timestamp checks shared by the rover and passive bench test."""

import math
from pathlib import Path
from time import monotonic

from ament_index_python.packages import get_package_share_directory
from pennair_vision.msg import AprilTagArray
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo

from payload.delivery import MAX_AGE_S, FrontCamera
from payload.tag_map import load_tag_map


def camera_signature(info):
    """Only the exposure stamp may vary while a maneuver is in progress."""
    if info.distortion_model not in ("", "plumb_bob", "rational_polynomial"):
        raise ValueError("Unsupported camera distortion model")
    if (
        not (info.k[0] > 0 and info.k[4] > 0 and info.k[8] == 1)
        or not 0 < info.k[2] < info.width
        or not 0 < info.k[5] < info.height
        or len(info.d) not in (0, 4, 5, 8, 12, 14)
        or not all(map(math.isfinite, (*info.k, *info.d)))
    ):
        raise ValueError("Invalid pinhole intrinsics or distortion")
    roi = info.roi
    return (
        info.header.frame_id,
        info.width,
        info.height,
        tuple(info.k),
        info.distortion_model,
        tuple(info.d),
        info.binning_x,
        info.binning_y,
        roi.x_offset,
        roi.y_offset,
        roi.width,
        roi.height,
        roi.do_rectify,
    )


class CameraInput(Node):
    def __init__(self, name, *, cli_args=None):
        super().__init__(name, cli_args=cli_args)
        param = self.declare_parameter
        path = Path(get_package_share_directory("payload")) / "config/aircraft_apriltag_map.yaml"
        self.camera = FrontCamera(
            load_tag_map(path),
            param("camera_offset_m", [0.058, 0.0, 0.050]).value,
            param("base_height_m", 0.02237).value,
            yaw_rad=param("camera_yaw_rad", 0.0).value,
            pitch_rad=param("camera_pitch_rad", 0.0).value,
            roll_rad=param("camera_roll_rad", 0.0).value,
        )
        self.inputs = {}
        self.sensor_inputs = []
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.subscribe_sensor(
            CameraInfo,
            "/payload_0/camera/camera_info",
            lambda msg: self.receive("camera", msg),
            qos,
        )
        self.subscribe_sensor(AprilTagArray, "/cv/result", self.on_tags, qos)

    def subscribe_sensor(self, kind, topic, callback, qos):
        self.sensor_inputs.append(self.create_subscription(kind, topic, callback, qos))

    def check_sources(self):
        for source in self.sensor_inputs:
            if source.get_publisher_count() != 1:
                raise ValueError(f"Need exactly one sensor publisher on {source.topic_name}")

    def receive(self, key, msg):
        self.inputs[key] = monotonic(), msg

    def on_tags(self, msg):
        raise NotImplementedError

    def fresh(self, key, now):
        if key not in self.inputs or now - self.inputs[key][0] > MAX_AGE_S:
            raise ValueError(f"Waiting for fresh {key}")
        return self.inputs[key][1]

    def camera_frame(self, msg, now):
        self.check_sources()
        stamp = Time.from_msg(msg.header.stamp).nanoseconds
        if stamp <= 0 or not 0 <= self.get_clock().now().nanoseconds - stamp <= MAX_AGE_S * 1e9:
            raise ValueError("Check camera timestamps and use_sim_time")
        info = self.fresh("camera", now)
        if info.header.frame_id and msg.header.frame_id != info.header.frame_id:
            raise ValueError("Mismatched camera frame IDs")
        camera_signature(info)
        return stamp, info
