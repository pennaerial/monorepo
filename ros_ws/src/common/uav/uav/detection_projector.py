from collections import deque

import numpy as np
import rclpy
from px4_msgs.msg import VehicleOdometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import CameraInfo
from vision_msgs.msg import Detection2DArray


class DetectionProjector(Node):
    def __init__(self) -> None:
        super().__init__("detection_projector")

        # Offset from the PX4 body origin to the camera center in meters
        # along the drone's forward, right, and down (FRD) axes
        # With zero IMU offset, the body origin is the flight controller's IMU
        # PX4 accounts for the IMU and GPS offsets in the reported body pose via params
        self.camera_offset_frd = np.array([0.0, 0.0, 0.0])

        # camera-to-body rotation for a downward camera with image top toward the nose
        # camera axes: +x image right, +y image down, +z out of the lens
        # intuitively, the drone's forward direction is the -y direction of the camera
        #
        # [forward]   [ 0 -1  0] [x_camera]   [-y_camera]
        # [right  ] = [ 1  0  0] [y_camera] = [ x_camera]
        # [down   ]   [ 0  0  1] [z_camera]   [ z_camera]
        self.R_body_from_camera = np.array([
            [0.0, -1.0, 0.0],
            [1.0,  0.0, 0.0],
            [0.0,  0.0, 1.0],
        ])

        # Global NED is the shared field frame in meters
        # Each drone's local PX4 origin is expressed WRT global NED here
        # Set this per drone before the mission. The NED axes are aligned
        self.local_origin_in_field_ned = np.array([0.0, 0.0, 0.0])
        self.ground_z_ned = 0.0 # assumes ground is at height 0.0

        self.camera_K: np.ndarray | None = None
        self.pose_buffer: deque[tuple[int, VehicleOdometry]] = deque(maxlen=200)
        self.subscription_ = self.create_subscription(
            Detection2DArray,
            "cv/yolo/result",
            self.detection_callback,
            10,
        )
        self.odometry_subscription = self.create_subscription(
            VehicleOdometry,
            "fmu/out/vehicle_odometry",
            self.odometry_callback,
            qos_profile_sensor_data,
        )
        self.camera_info_subscription = self.create_subscription(
            CameraInfo,
            "camera/camera_info",
            self.camera_info_callback,
            qos_profile_sensor_data,
        )

    def detection_callback(self, msg: Detection2DArray) -> None:
        """Handle detections from one image frame."""
        K = self.camera_K
        if K is None or not msg.detections:
            return

        timestamp = msg.header.stamp
        timestamp_ns = timestamp.sec * 1_000_000_000 + timestamp.nanosec

        # find vehicle pose at the timestamp of image capture
        vehicle_pose = self.pose_at(timestamp_ns)
        if vehicle_pose is None:
            return

        # Quaternion: PX4 gives (w, x, y, z), SciPy expects (x, y, z, w)
        w, x, y, z = vehicle_pose.q
        quat_xyzw = np.array([x, y, z, w])
        body_ned = np.asarray(vehicle_pose.position, dtype=float)
        if not (np.isfinite(body_ned).all() and np.isfinite(quat_xyzw).all() and np.any(quat_xyzw)):
            return

        # Camera optical frame -> drone body frame (FRD) -> global NED
        
        # General rotation matrix
        #     [ r11  r12  r13 ]
        # R = [ r21  r22  r23 ]
        #     [ r31  r32  r33 ]

        # Drone (FRD) -> NED rotation matrix
        R_ned_from_body = Rotation.from_quat(quat_xyzw).as_matrix()

        # Homogeneous transformation of camera pose in global NED frame
        #     [ r11  r12  r13  tx ]
        # T = [ r21  r22  r23  ty ]  # R: rotation of camera WRT NED
        #     [ r31  r32  r33  tz ]  # (tx, ty, tz): translation of camera WRT global origin
        #     [  0    0    0    1 ]
        #
        # The 3x3 left block rotates camera rays. The last column is the camera
        # center position in global NED. Rotate the camera offset from body FRD into NED
        # before adding it to the body position.
        camera_ned = (
            self.local_origin_in_field_ned + body_ned + R_ned_from_body @ self.camera_offset_frd
        )
        tx, ty, tz = camera_ned.tolist()
        R_ned_from_camera = R_ned_from_body @ self.R_body_from_camera
        (r11, r12, r13), (r21, r22, r23), (r31, r32, r33) = R_ned_from_camera.tolist()
        height_above_ground = self.ground_z_ned - tz

        # Camera Intrinsic Matrix
        #     [ fx   0  cx ]   fx, fy: focal lengths
        # K = [  0  fy  cy ]   cx, cy: center offsets
        #     [  0   0   1 ]
        fx, fy, cx, cy = (float(K[0, 0]), float(K[1, 1]), float(K[0, 2]), float(K[1, 2]))

        # (X, Y, 1) is the ray from camera to object center in camera frame
        # Pinhole projection from a camera ray [X, Y, 1] to pixel (u, v).
        # [u]   [fx  0 cx] [X]   [fx*X + cx]
        # [v] = [ 0 fy cy] [Y] = [fy*Y + cy]
        # [1]   [ 0  0  1] [1]   [    1    ]
        #
        # Solve the first two rows for X and Y below. This omits lens distortion.

        points_ned = []
        for detection in msg.detections:
            center = detection.bbox.center.position
            X = (center.x - cx) / fx
            Y = (center.y - cy) / fy

            # Rotate the camera ray into global NED:
            # [qx]   [r11 r12 r13] [X]
            # [qy] = [r21 r22 r23] [Y]
            # [qz]   [r31 r32 r33] [1]
            ray_x = r11 * X + r12 * Y + r13
            ray_y = r21 * X + r22 * Y + r23
            ray_z = r31 * X + r32 * Y + r33
            if abs(ray_z) < 1e-6:
                continue

            # let (x_w, y_w, z_w) be position of object in global NED frame
            # it's equal to position of camera in global NED frame plus the ray from camera to mine scaled by s
            # Start at the camera center and scale the ray by s.
            # [x_w]   [tx]       [ray_x]
            # [y_w] = [ty] + s * [ray_y]
            # [z_w]   [tz]       [ray_z]
            #
            # since object is on the ground, set z_w = 0.0 and solve the last row for s
            # A positive s means the object is in front of the camera (which it should be)
            s = height_above_ground / ray_z
            if s > 0.0:
                x_w = tx + s * ray_x
                y_w = ty + s * ray_y
                points_ned.append([x_w, y_w, self.ground_z_ned])

        # TODO: Publish the points with the image timestamp and global NED frame ID.
        self.get_logger().debug(f"Projected points in NED: {points_ned}")

    def odometry_callback(self, msg: VehicleOdometry) -> None:
        if msg.pose_frame != VehicleOdometry.POSE_FRAME_NED:
            return
        
        # convert from microsecs to nanosecs
        timestamp_ns = msg.timestamp_sample * 1000
        self.pose_buffer.append((timestamp_ns, msg))

    def camera_info_callback(self, msg: CameraInfo) -> None:
        # Intrinsic Matrix
        #     [ fx   0  cx ]
        # K = [  0  fy  cy ]
        #     [  0   0   1 ]

        K = np.asarray(msg.k, dtype=np.float64).reshape(3, 3)
        if not np.isfinite(K).all() or K[0, 0] <= 0 or K[1, 1] <= 0:
            return  # Keep listening until a valid calibration arrives

        self.camera_K = K
        self.destroy_subscription(self.camera_info_subscription)
        self.camera_info_subscription = None

    def pose_at(self, time_ns: int) -> VehicleOdometry | None:
        # TODO: interpolate time instead of finding just the closest
        # can consider making this faster with bisect
        nearest_reading = min(self.pose_buffer, key=lambda x: abs(x[0] - time_ns), default=None)
        if nearest_reading is None:
            return None

        timestamp_ns, odometry = nearest_reading
        if abs(timestamp_ns - time_ns) > 10_000_000: # reject readings > 10ms old
            return None
        return odometry


def main(args=None) -> None:
    rclpy.init(args=args)
    node = None

    try:
        node = DetectionProjector()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
