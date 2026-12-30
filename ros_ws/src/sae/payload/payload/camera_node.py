"""Run the same single-worker cropped detector as the Gazebo camera trials."""

import cv2
import rclpy
from geometry_msgs.msg import Point32
from pennair_vision.msg import AprilTag, AprilTagArray
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image

from payload.tag_detector import Detector
from payload.tag_image import detect, image_view


def decode(message, info, detector, pitch_rad=0.0, roll_rad=0.0):
    if (
        (message.width, message.height) != (info.width, info.height)
        or message.header.frame_id != info.header.frame_id
        or not 0 < info.k[2] < info.width
    ):
        raise ValueError("CameraInfo does not match the raw image")
    pixels = image_view(message)
    result = AprilTagArray(header=message.header)
    for tag in detect(
        detector,
        pixels,
        info.k,
        bgr=message.encoding == "bgr8",
        pitch_rad=pitch_rad,
        roll_rad=roll_rad,
    ):
        result.detections.append(
            AprilTag(
                id=tag.id,
                family=tag.family,
                hamming=tag.hamming,
                decision_margin=tag.decision_margin,
                corners=[Point32(x=p.x, y=p.y) for p in tag.corners],
                centre=Point32(x=tag.center[0], y=tag.center[1]),
                homography=tag.homography.tolist(),
                pose_valid=False,
            )
        )
    return result


class TagCamera(Node):
    def __init__(self, *, cli_args=None):
        super().__init__("payload_tags", cli_args=cli_args)
        cv2.setNumThreads(1)
        self.detector = Detector(families="tag36h11", nthreads=1, quad_decimate=1.0)
        self.pitch = self.declare_parameter("camera_pitch_rad", 0.0).value
        self.roll = self.declare_parameter("camera_roll_rad", 0.0).value
        self.info = None
        self.last = 0
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.results = self.create_publisher(AprilTagArray, "/cv/result", qos)
        self.calibrations = self.create_subscription(
            CameraInfo, "/payload_0/camera/camera_info", self.calibration, qos
        )
        self.images = self.create_subscription(
            Image, "/payload_0/camera/image_raw", self.frame, qos
        )

    def calibration(self, info):
        self.info = info

    def frame(self, message):
        if self.info is None:
            return
        if self.images.get_publisher_count() != 1 or self.calibrations.get_publisher_count() != 1:
            self.get_logger().warning(
                "Need one camera and one calibration source", throttle_duration_sec=2.0
            )
            self.info = None
            return
        stamp = Time.from_msg(message.header.stamp).nanoseconds
        age = self.get_clock().now().nanoseconds - stamp
        if stamp <= self.last or not 0 <= age <= 150_000_000:
            return
        self.last = stamp
        try:
            self.results.publish(decode(message, self.info, self.detector, self.pitch, self.roll))
        except (ValueError, cv2.error) as exc:
            self.get_logger().warning(str(exc), throttle_duration_sec=2.0)


def main(args=None):
    rclpy.init(args=args)
    node = TagCamera()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
