"""Read-only ROS bridge for the delivery coordinate recorder."""

from pathlib import Path
from time import monotonic

import cv2
import rclpy
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PointStamped
from pennair_vision.msg import AprilTagArray
from px4_msgs.msg import SensorGps, VehicleAttitude
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo
from std_srvs.srv import Trigger

from payload.delivery import MAX_AGE_S, Aircraft, Delivery, FrontCamera
from payload.tag_map import load_tag_map


class DeliveryNode(Node):
    def __init__(self):
        super().__init__("delivery_position")
        param = self.declare_parameter
        self.delivery = Delivery(
            param("payload_id", -1).value,
            param("antenna_to_tag21_frd_m", [float("nan")] * 3).value,
            param("map_to_frd_xyzw", [float("nan")] * 4).value,
        )
        path = Path(get_package_share_directory("payload")) / "config/aircraft_apriltag_map.yaml"
        self.camera = FrontCamera(
            load_tag_map(path),
            param("camera_offset_m", [0.058, 0.0, 0.050]).value,
            param("base_height_m", 0.02237).value,
        )
        self.directory = param("directory", "~/.ros/payload_deliveries").value
        self.inputs = {}
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        for kind, topic, key in (
            (SensorGps, "/fmu/out/vehicle_gps_position", "gps"),
            (VehicleAttitude, "/fmu/out/vehicle_attitude", "attitude"),
            (CameraInfo, "/payload_0/camera/camera_info", "camera"),
        ):
            self.create_subscription(kind, topic, lambda msg, k=key: self.receive(k, msg), qos)
        self.create_subscription(AprilTagArray, "/cv/result", self.on_tags, qos)
        self.relative = self.create_publisher(PointStamped, "~/relative", 1)
        self.create_service(Trigger, "~/park", self.park)

    def receive(self, key, msg):
        # Use PX4 timestamps to detect repeats and restarts. Use the local
        # monotonic clock for arrival age because camera and PX4 epochs can differ.
        if key != "camera" and key in self.inputs:
            previous = self.inputs[key][1]
            if msg.timestamp == previous.timestamp:
                return
            if msg.timestamp < previous.timestamp:
                self.inputs.clear()
                self.delivery.samples.clear()
        self.inputs[key] = monotonic(), msg

    def fresh(self, key, now):
        if key not in self.inputs or now - self.inputs[key][0] > MAX_AGE_S:
            raise ValueError(f"Waiting for fresh {key}")
        return self.inputs[key][1]

    def aircraft(self, now):
        gps = self.fresh("gps", now)
        attitude = self.fresh("attitude", now)
        return Aircraft(
            gps.latitude_deg,
            gps.longitude_deg,
            gps.fix_type,
            gps.timestamp,
            attitude.timestamp,
            tuple(map(float, attitude.q)),
        )

    def on_tags(self, msg):
        if self.delivery.saved:
            return
        now = monotonic()
        try:
            stamp = Time.from_msg(msg.header.stamp).nanoseconds
            if not 0 <= self.get_clock().now().nanoseconds - stamp <= MAX_AGE_S * 1e9:
                raise ValueError("Check camera timestamps and use_sim_time")
            info = self.fresh("camera", now)
            if info.distortion_model not in ("", "plumb_bob", "rational_polynomial"):
                raise ValueError("Unsupported camera distortion model")
            base, ids = self.camera.locate(msg.detections, info.k, info.d)
            point = PointStamped()
            point.header.stamp = msg.header.stamp
            point.header.frame_id = "aircraft_front_spar"
            point.point.x, point.point.y, point.point.z = map(float, base)
            self.relative.publish(point)
            fix = self.delivery.observe(stamp, now, self.aircraft(now), base, ids)
            self.get_logger().info(
                f"Payload {fix['latitude_deg']:.8f}, {fix['longitude_deg']:.8f} from {ids}",
                throttle_duration_sec=1.0,
            )
        except (ValueError, cv2.error) as exc:
            self.delivery.samples.clear()
            self.get_logger().warning(str(exc), throttle_duration_sec=2.0)

    def park(self, request, response):
        try:
            now = monotonic()
            self.aircraft(now).validate()
            path = self.delivery.park(now, self.directory)
            response.success = True
            response.message = f"Saved {path}"
        except (ValueError, OSError) as exc:
            response.success = False
            response.message = str(exc)
        return response


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = DeliveryNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
