"""Read-only ROS bridge for the delivery coordinate recorder."""

from time import monotonic

import cv2
import rclpy
from geometry_msgs.msg import PointStamped
from px4_msgs.msg import SensorGps, VehicleAttitude
from rclpy.executors import ExternalShutdownException
from rclpy.qos import QoSProfile, ReliabilityPolicy
from std_srvs.srv import Trigger

from payload.camera_input import CameraInput
from payload.delivery import Aircraft, Delivery


class DeliveryNode(CameraInput):
    def __init__(self, name="delivery_position"):
        super().__init__(name)
        param = self.declare_parameter
        self.delivery = Delivery(
            param("payload_id", -1).value,
            param("antenna_to_tag21_frd_m", [float("nan")] * 3).value,
            param("map_to_frd_xyzw", [float("nan")] * 4).value,
        )
        self.directory = param("directory", "~/.ros/payload_deliveries").value
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        for kind, topic, key in (
            (SensorGps, "/fmu/out/vehicle_gps_position", "gps"),
            (VehicleAttitude, "/fmu/out/vehicle_attitude", "attitude"),
        ):
            self.subscribe_sensor(kind, topic, lambda msg, k=key: self.receive(k, msg), qos)
        self.relative = self.create_publisher(PointStamped, "~/relative", 1)
        if name == "delivery_position":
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
        super().receive(key, msg)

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

    def decode(self, msg, now):
        stamp, info = self.camera_frame(msg, now)
        return stamp, *self.camera.pose(msg.detections, info.k, info.d)

    def on_tags(self, msg):
        if self.delivery.saved:
            return
        now = monotonic()
        try:
            stamp, base, _, ids = self.decode(msg, now)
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
            path = self.delivery.park(
                now, self.directory, simulation=self.get_parameter("use_sim_time").value
            )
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
