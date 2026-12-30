"""Optional ROS 2 integration test. All topics are remapped to a unique test namespace."""

import json
import math
import time
import unittest
from copy import deepcopy
from pathlib import Path
from threading import Event
from unittest.mock import patch
from uuid import uuid4

import cv2
import numpy as np
import yaml
from test_payload_capture import DOCK, record
from test_payload_parking import MOUNT, ControllerTest, aircraft, survey

try:
    import rclpy
except ImportError:
    rclpy = None

if rclpy:
    from geometry_msgs.msg import Point32, Vector3
    from payload.dlz import SPAR_OFFSET, direction, planar_rotation
    from payload.parking_node import ParkingNode
    from payload.permission import Contacts
    from payload_interfaces.msg import MotorState
    from pennair_vision.msg import AprilTag, AprilTagArray
    from px4_msgs.msg import (
        SensorCombined,
        SensorGps,
        VehicleAttitude,
        VehicleLandDetected,
        VehicleStatus,
    )
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import CameraInfo, Image, Imu
    from std_msgs.msg import Bool, String
    from std_srvs.srv import Trigger

AIRCRAFT = {
    "vehicle_land_detected": "VehicleLandDetected",
    "vehicle_status_v1": "VehicleStatus",
    "vehicle_attitude": "VehicleAttitude",
    "vehicle_gps_position": "SensorGps",
}
RAW = "/payload_0/camera/image_raw"
SENSORS = ("/imu", "/motor_state", "/cv/result", "/payload_0/camera/camera_info")


class TestContacts:
    def __init__(self, attached):
        self.current = Contacts(not attached, attached, not attached)

    def read(self):
        return self.current

    def close(self):
        pass


class TextureCamera:
    """Project the aircraft print files. Only the ROS detector sees the pixels."""

    def __init__(self, namespace):
        from payload.camera_node import TagCamera

        args = ["--ros-args", "-r", f"__ns:={namespace}"]
        for name in (RAW, *SENSORS[2:]):
            args.extend(("-r", f"{name}:={namespace}{name}"))
        self.detector = TagCamera(cli_args=args)
        self.textures = {}
        path = Path(__file__).resolve().parents[1] / "gz-models/models/AprilTag36h11"
        for n in range(20, 28):
            tile = cv2.imread(str(path / f"tag36h11_{n:05d}.png"), cv2.IMREAD_GRAYSCALE)
            self.textures[n] = cv2.resize(tile, (200, 200), interpolation=cv2.INTER_NEAREST)
        # Native detector corner order at the exact black/white boundary of the print.
        self.square = np.float32([[180, 20], [20, 20], [20, 180], [180, 180]]) - 0.5

    def render(self, info, tags):
        gray = np.full((info.height, info.width), 166, np.uint8)
        for i, px in tags:
            h = cv2.getPerspectiveTransform(self.square, px.astype(np.float32))
            cv2.warpPerspective(
                self.textures[i],
                h,
                (info.width, info.height),
                dst=gray,
                borderMode=cv2.BORDER_TRANSPARENT,
            )
        return Image(
            header=info.header,
            height=info.height,
            width=info.width,
            step=info.width,
            encoding="mono8",
            data=gray.tobytes(),
        )


class TestRover:
    """Simple test plant, separate from the Gazebo physics and image checks."""

    def __init__(self, source, bridge, namespace, start, pixels=False):
        self.source = source
        self.bridge = bridge
        self.xy = np.array(start[:2])
        self.yaw = start[2]
        self.ticks = np.zeros(2)
        self.cmd = np.zeros(2)
        self.moved = False
        self.stopped = False
        self.send_wheels = True
        self.esp_boot_ns = time.monotonic_ns()
        self.last = time.monotonic()
        self.next_image = self.last
        self.next_feedback = self.last
        self.image_period = 1 / 15 if pixels else 0.10
        self.renderer = TextureCamera(namespace) if pixels else None
        topics = list(SENSORS)
        if pixels:
            topics[2] = RAW
        self.sensors = [
            source.create_publisher(kind, namespace + name, qos_profile_sensor_data)
            for kind, name in zip(
                (Imu, MotorState, Image if pixels else AprilTagArray, CameraInfo), topics
            )
        ]
        self.subscription = source.create_subscription(
            Vector3, namespace + "/payload/wheel_target", self.command, qos_profile_sensor_data
        )

    def command(self, msg):
        self.cmd[:] = msg.x, msg.y
        if msg.z == 0:
            self.stopped = True
        elif np.any(self.cmd):
            if self.stopped:
                raise AssertionError("Restart after stop")
            self.moved = True

    def stamp_imu(self, imu):
        # Match the ESP's boot clock even when the host synchronizes its wall clock.
        elapsed_ns = time.monotonic_ns() - self.esp_boot_ns
        imu.header.stamp.sec, imu.header.stamp.nanosec = divmod(elapsed_ns, 10**9)

    def step(self, stamp):
        now = time.monotonic()
        dt = now - self.last
        self.last = now
        radius, track, axle, ticks = self.bridge.calibration.geometry
        self.ticks += self.cmd * dt * ticks / math.tau
        turn = (self.cmd[1] - self.cmd[0]) * radius / track
        yaw = math.remainder(self.yaw + turn * dt, math.tau)
        self.xy += direction(self.yaw + turn * dt / 2) * self.cmd.mean() * dt * radius
        self.xy += (direction(self.yaw) - direction(yaw)) * axle
        self.yaw = yaw
        # Keep the test plant at 40 Hz but sample the rover at 10 Hz.
        if now >= self.next_feedback:
            self.next_feedback = max(self.next_feedback + 0.10, now + 0.05)
            imu = Imu()
            self.stamp_imu(imu)
            imu.angular_velocity.z = float(turn)
            self.sensors[0].publish(imu)
            if self.send_wheels:
                self.sensors[1].publish(
                    MotorState(
                        left_encoder_count=round(self.ticks[0]),
                        right_encoder_count=round(self.ticks[1]),
                    )
                )
        if now < self.next_image:
            return
        self.next_image = max(self.next_image + self.image_period, now + self.image_period / 2)
        w, h = (800, 600) if self.renderer else (1280, 960)
        info = CameraInfo(width=w, height=h, distortion_model="plumb_bob")
        info.header.frame_id = "payload_camera"
        info.header.stamp = stamp
        focal = 1061.0 if self.bridge.calibration.standard_lens else 540.0
        focal *= w / 1280
        info.k = [focal, 0.0, w / 2, 0.0, focal, h / 2, 0.0, 0.0, 1.0]
        self.sensors[3].publish(info)
        msg = AprilTagArray(header=info.header)
        visible = []
        camera = self.bridge.camera
        rot = planar_rotation(self.yaw)
        lens = np.r_[
            self.xy - SPAR_OFFSET + rot @ camera.offset[:2], camera.expected_z + camera.offset[2]
        ]
        for i, points in camera.all_points.items():
            delta = points - lens
            forward, left = (delta[:, :2] @ rot).T
            if np.min(forward) < 0.065 or camera.normals[i] @ delta.mean(axis=0) <= 0:
                continue
            px = np.array([w / 2 - left * focal / forward, h / 2 - delta[:, 2] * focal / forward]).T
            if self.renderer:
                if np.all(px.max(axis=0) >= 0) and np.all(px.min(axis=0) < [w, h]):
                    visible.append((i, px))
                continue
            if (px < 0).any() or (px > [w, h]).any():
                continue
            tag = AprilTag(family=camera.family, id=i, hamming=0, decision_margin=60.0)
            tag.corners = [Point32(x=float(x), y=float(y)) for x, y in px]
            msg.detections.append(tag)
        self.sensors[2].publish(self.renderer.render(info, visible) if self.renderer else msg)


@unittest.skipUnless(rclpy, "Optional test requires a sourced ROS 2 workspace")
class RawCameraTest(unittest.TestCase):
    def test_native_tags_survive_crop_and_ros_serialization(self):
        from payload.camera_node import decode
        from payload.tag_detector import Detector
        from rclpy.serialization import deserialize_message, serialize_message

        source = Path(__file__).resolve().parents[1] / "records/assets/wrapped-front.png"
        pixels = cv2.imread(str(source), cv2.IMREAD_GRAYSCALE)
        height, width = pixels.shape
        info = CameraInfo(
            width=width, height=height, k=[540.0, 0.0, 640.0, 0.0, 540.0, 480.0, 0.0, 0.0, 1.0]
        )
        info.header.frame_id = "payload_camera"
        image = Image(
            width=width,
            height=height,
            encoding="mono8",
            step=width,
            data=pixels.tobytes(),
        )
        image.header.frame_id = info.header.frame_id
        image.header.stamp.sec = 45
        detector = Detector(families="tag36h11", nthreads=1, quad_decimate=1.0)
        message = deserialize_message(
            serialize_message(decode(image, info, detector)), AprilTagArray
        )
        self.assertEqual(message.header, image.header)
        detections = {tag.id: tag for tag in message.detections}
        self.assertEqual(set(detections), {20, 21, 22})
        spar = detections[21]
        self.assertAlmostEqual(spar.centre.x, 640, delta=2)
        self.assertAlmostEqual(spar.centre.y, 470, delta=2)
        self.assertFalse(spar.pose_valid)
        self.assertEqual(len(spar.corners), 4)
        self.assertAlmostEqual(spar.homography[5] / spar.homography[8], spar.centre.y, delta=0.1)
        image.header.frame_id = "another_camera"
        with self.assertRaises(ValueError):
            decode(image, info, detector)


@unittest.skipUnless(rclpy, "Optional test requires a sourced ROS 2 workspace")
class BridgeTest(ControllerTest):
    def setUp(self):
        prefix = "/payload_test_" + uuid4().hex
        pad = survey()
        directory = Path(self.folder.name)
        file = directory / "pad.json"
        file.write_text(json.dumps(pad.wgs84.tolist()))
        waiting = directory / "waiting.json"
        self.parked_at_handoff = None
        self.auto = self._testMethodName.startswith("test_auto")
        waiting_record = record(pad, [-0.9144, 0.9144], -math.pi / 4)
        prior = dict(attempt_id="earlier", payload_id=1, saved_utc="2026-12-27T11:20:30Z")
        if self.auto:
            waiting_record.update(prior)
        waiting.write_text(json.dumps(waiting_record))
        params = dict(
            survey=str(file),
            pilot_library=self.lib._name,
            simulation_only=True,
            release_pose=DOCK,
            directory=str(directory),
            antenna_to_tag21_frd_m=[0.0, 0.0, 0.0],
            map_to_frd_xyzw=list(map(float, MOUNT)),
            exchange_id="integration",
            enable_drive=True,
            standard_lens=self.auto,
        )
        args = ["--ros-args"]
        config = {}
        for name in (*AIRCRAFT, "sensor_combined"):
            args += ["-r", f"/fmu/out/{name}:={prefix}/{name}"]
        for i, name in enumerate(("delivery_parking", "capture_approach")):
            ns = prefix + f"/r{i}"
            args += ["-r", f"{name}:__ns:={ns}"]
            for topic in (*SENSORS, "/payload/wheel_target"):
                args += ["-r", f"{name}:{topic}:={ns}{topic}"]
            settings = dict(deepcopy(params), payload_id=i, peer_id=1 - i)
            settings["parked_record" if i else "peer_record"] = str(waiting)
            if self.auto:
                path = directory / f"mission-{i}.json"
                path.write_text(
                    json.dumps(
                        dict(
                            attempt_id="test-1",
                            payload_id=i,
                            aircraft_id=1,
                            exchange_id="integration",
                            role="capture" if i else "delivery",
                            reserve_s=40,
                            delivery_motion_approved=True,
                            calibration_verified=True,
                            prior=dict(prior, eligible=True, still_supported=True),
                        )
                    )
                )
                settings["mission_file"] = str(path)
            config[ns + "/" + name] = {"ros__parameters": settings}
        parameters = directory / "test.yaml"
        parameters.write_text(yaml.safe_dump(config))
        args += ["--params-file", str(parameters)]
        args += ["-r", f"capture_approach:~/handoff:={prefix}/r0/delivery_parking/parked"]
        rclpy.init(args=args)
        self.addCleanup(rclpy.shutdown)
        self.source = rclpy.create_node("rover_test")
        self.addCleanup(self.source.destroy_node)
        self.executor = SingleThreadedExecutor()
        self.executor.add_node(self.source)
        self.pins = [TestContacts(True), TestContacts(False)] if self.auto else [None, None]
        self.outbound = ParkingNode(test_contacts=self.pins[0])
        self.addCleanup(self.outbound.destroy_node)
        self.inbound = ParkingNode(returning=True, test_contacts=self.pins[1])
        self.addCleanup(self.inbound.destroy_node)
        self.addCleanup(self.executor.shutdown)
        for n in (self.outbound, self.inbound):
            self.executor.add_node(n)
            self.assertTrue(n.target.topic_name.startswith(prefix + "/"))
        pixels = self._testMethodName in (
            "test_auto_exchange_from_images",
            "test_auto_camera_check",
        )
        self.rovers = [
            TestRover(self.source, self.outbound, prefix + "/r0", [-0.28, 0.018, 0], pixels),
            TestRover(
                self.source, self.inbound, prefix + "/r1", [-0.9144, 0.9144, -math.pi / 4], pixels
            ),
        ]
        for rover in self.rovers:
            if rover.renderer:
                detector = rover.renderer.detector
                self.addCleanup(detector.destroy_node)
                self.executor.add_node(detector)
                self.assertTrue(detector.results.topic_name.startswith(prefix + "/"))
        self.flight = [
            self.source.create_publisher(
                globals()[kind], prefix + "/" + name, qos_profile_sensor_data
            )
            for name, kind in AIRCRAFT.items()
        ]
        self.air = False
        self.shake = 0.0
        self.winch = self.lower = False
        if self.auto:
            self.accel = self.source.create_publisher(
                SensorCombined, prefix + "/sensor_combined", qos_profile_sensor_data
            )
            for i, output in enumerate(("lower", "winch")):
                n = (self.outbound, self.inbound)[i]
                self.source.create_subscription(
                    Bool,
                    n.get_fully_qualified_name() + "/ready_to_" + output,
                    lambda msg, key=output: setattr(self, key, msg.data),
                    qos_profile_sensor_data,
                )
        self.armed = False
        self.last_armed = None
        self.next_land = self.next_status = self.next_gps = 0
        self.timer = self.source.create_timer(0.025, self.send)
        self.until(
            lambda: all(
                n.count_subscribers(n.target.topic_name) == 1 for n in (self.outbound, self.inbound)
            ),
            3,
        )
        self.until(
            lambda: all(
                len(r.bridge.imu) >= 5
                and r.bridge.counts
                and len(r.bridge.inputs) == 5
                and r.bridge.detector_time
                for r in self.rovers
            ),
            3,
        )

    def send(self):
        stamp = self.source.get_clock().now().to_msg()
        now = time.monotonic()
        plane = aircraft([0, 0], now=now)
        us = plane.gps_us
        # Stagger periodic reports as on the flight branch. A change of
        # arming state must reach the rover ahead of the next heartbeat.
        if self.auto:
            self.accel.publish(
                SensorCombined(
                    timestamp=us,
                    accelerometer_m_s2=[0.0, 0.0, -9.80665],
                    gyro_rad=[self.shake, 0.0, 0.0],
                    accelerometer_integral_dt=25000,
                    gyro_integral_dt=25000,
                )
            )
        if now >= self.next_land:
            self.flight[0].publish(
                VehicleLandDetected(
                    timestamp=us,
                    landed=not self.air,
                    ground_contact=not self.air,
                    at_rest=not self.air,
                )
            )
            self.next_land = now + 1.0
        if now >= self.next_status or self.last_armed != self.armed:
            self.flight[1].publish(
                VehicleStatus(timestamp=us, arming_state=2 if self.armed else 1, system_id=1)
            )
            self.last_armed = self.armed
            self.next_status = now + 0.5
        self.flight[2].publish(VehicleAttitude(timestamp=us, q=list(plane.q_wxyz)))
        if now >= self.next_gps:
            self.flight[3].publish(
                SensorGps(
                    timestamp=us,
                    latitude_deg=plane.latitude_deg,
                    longitude_deg=plane.longitude_deg,
                    fix_type=6,
                    eph=0.01,
                    vel_ned_valid=True,
                )
            )
            self.next_gps = now + 0.2
        for rover in self.rovers:
            rover.step(stamp)
        # A completes Delivery before B starts. Keep checking A's pose
        # for the whole return, even when B stops for another camera fix.
        delivered, waiting = self.rovers
        if self.inbound.pending_peer is not None or self.inbound.active or waiting.moved:
            self.assertTrue(delivered.stopped and not delivered.cmd.any())
            self.assertTrue(self.outbound.delivery.saved)
            self.assertFalse(self.outbound.active)
            pose = (*delivered.xy, delivered.yaw)
            if self.parked_at_handoff is None:
                self.parked_at_handoff = pose
            self.assertEqual(pose, self.parked_at_handoff)

    def until(self, condition, seconds):
        end = time.monotonic() + seconds
        while not condition():
            self.assertLess(
                time.monotonic(), end, (self.outbound.last_state, self.inbound.last_state)
            )
            self.executor.spin_once(timeout_sec=0.05)

    def call(self, node, name):
        client = self.source.create_client(Trigger, node.get_fully_qualified_name() + "/" + name)
        # Discovery must not block the synthetic sensor timers in this executor.
        self.until(client.service_is_ready, 2)
        future = client.call_async(Trigger.Request())
        self.until(future.done, 2)
        return future.result()

    def begin(self):
        for n, s in (
            (self.inbound, "prepare"),
            (self.outbound, "prepare"),
            (self.inbound, "start"),
            (self.outbound, "released"),
        ):
            result = self.call(n, s)
            self.assertTrue(result.success, result.message)
        self.assertFalse(self.call(self.outbound, "released").success)

    def land_and_settle(self):
        self.assertFalse(self.lower or self.winch or self.outbound.started)
        self.armed = self.air = True
        self.next_land = 0
        self.until(lambda: all(n.permission.flight.flown for n in (self.inbound, self.outbound)), 5)
        self.air = False
        self.next_land = 0
        self.shake = 0.3
        self.until(lambda: self.outbound.inputs["land"][1].landed, 1)
        self.assertFalse(self.lower or self.inbound.started)
        self.armed = False
        self.until(lambda: self.outbound.permission.flight.disarmed, 1)
        self.assertFalse(self.lower or self.winch or any(r.moved for r in self.rovers))
        self.shake = 0.0

    def airborne_and_land(self):
        self.land_and_settle()
        self.until(lambda: self.lower and self.inbound.waiting_since is not None, 6)
        self.assertFalse(self.winch or any(r.moved for r in self.rovers))

    def test_auto_camera_check(self):
        from payload.camera_check import CameraCheck

        checks = []
        for rover, view in zip(self.rovers, ("dock", "park")):
            ns = rover.bridge.get_namespace()
            pose = json.dumps([*rover.xy, rover.yaw])
            args = [
                "--ros-args",
                "-r",
                f"__ns:={ns}",
                "-p",
                f"view:={view}",
                "-p",
                f"measured_pose:={pose}",
            ]
            for name in SENSORS[2:]:
                args.extend(("-r", f"{name}:={ns}{name}"))
            check = CameraCheck(cli_args=args)
            self.addCleanup(check.destroy_node)
            self.executor.add_node(check)
            checks.append(check)
        self.until(lambda: all(c.polls >= 10 for c in checks), 5)
        for check in checks:
            result = check.report()
            self.assertGreater(result["usable_hz"], 5, result)
            self.assertGreater(result["fitted_hz"], 5, result)
            self.assertLess(result["xy_error_p95_mm"], 20, result)
            self.assertLess(result["heading_error_p95_deg"], 3, result)
            self.assertTrue(check.eligible)
        self.assertFalse(self.lower or self.winch or any(r.moved for r in self.rovers))

    def test_auto_exchange_from_images(self):
        self.exchange_and_winch()
        self.assertLess(np.linalg.norm(self.rovers[1].xy - DOCK[:2]), 0.020)
        self.assertLess(abs(self.rovers[1].yaw), 0.10)

    def test_auto_exchange_and_winch(self):
        self.exchange_and_winch()

    def exchange_and_winch(self):
        self.airborne_and_land()
        self.pins[0].current = Contacts(True, False, False)
        self.until(lambda: not self.lower, 1)
        self.assertFalse(self.outbound.started)
        self.pins[0].current = Contacts(True, False, True)
        self.until(
            lambda: (
                self.winch
                or any(n.last_state.startswith("hold") for n in (self.outbound, self.inbound))
            ),
            90,
        )
        self.assertTrue(self.winch, (self.outbound.last_state, self.inbound.last_state))
        self.assertIsNotNone(self.parked_at_handoff)
        self.assertTrue(all(r.stopped and r.moved and not r.cmd.any() for r in self.rovers))
        self.assertEqual(
            json.loads(self.outbound.delivery.saved.read_text())["attempt_id"], "test-1"
        )
        self.shake = 0.2
        self.until(lambda: not self.winch, 0.4)
        self.assertTrue(self.inbound.last_state.startswith("hold"))

    def test_auto_slow_camera_prevents_release(self):
        self.airborne_and_land()
        self.rovers[0].image_period = 0.35
        self.until(lambda: self.outbound.last_state.startswith("hold"), 1.5)
        self.until(lambda: not self.lower, 0.5)
        self.assertFalse(self.outbound.started or self.rovers[0].moved)
        self.assertIn("Camera stream interrupted during release", self.outbound.last_state)
        self.assertRegex(self.outbound.last_state, r"\((detector|drive ticks) ")

    def test_auto_gyro_reset_stops_drive(self):
        self.airborne_and_land()
        self.pins[0].current = Contacts(True, False, True)
        self.until(lambda: self.rovers[0].moved, 2)
        old = Imu()
        old.header.stamp.sec = 1
        self.outbound.gyro(old)
        self.until(lambda: self.rovers[0].stopped, 0.3)
        self.assertIn("Gyro clock", self.outbound.last_state)
        self.assertFalse(self.winch or self.lower or self.rovers[1].moved)

    def pause_route_search(self):
        started, resume = Event(), Event()
        original = self.outbound.plan

        def delayed_plan(*args):
            started.set()
            if not resume.wait(5):
                raise RuntimeError("Planner blocked the ROS executor")
            return original(*args)

        with patch.object(self.outbound, "plan", delayed_plan):
            self.addCleanup(resume.set)
            self.land_and_settle()
            self.until(started.is_set, 6)
        self.assertIsNone(self.outbound.pilot)
        return resume

    def test_auto_checks_permission_after_planning(self):
        gate = self.outbound.permission
        with patch.object(gate, "sample", wraps=gate.sample) as check:
            resume = self.pause_route_search()
            baseline = self.outbound.last_imu
            # Service several gyro deadlines while the planner is busy.
            self.until(lambda: self.outbound.last_imu > baseline + 400_000_000, 2)
            check.assert_not_called()
            self.assertFalse(self.lower or self.winch or any(r.moved for r in self.rovers))
            resume.set()
            self.until(lambda: self.outbound.pilot is not None, 2)
            check.assert_not_called()
            accepted = time.monotonic()
            self.until(lambda: self.lower and self.inbound.waiting_since is not None, 6)
            self.assertGreater(check.call_args_list[0].args[0], accepted)

    def test_auto_abort_discards_late_route(self):
        resume = self.pause_route_search()
        pending = self.outbound.planning
        self.assertTrue(self.call(self.outbound, "abort").success)
        self.assertIsNone(self.outbound.planning)
        resume.set()
        self.until(pending.done, 2)
        self.assertIsNotNone(pending.result())
        stamp = self.outbound.last_imu
        self.until(lambda: self.outbound.last_imu > stamp + 200_000_000, 2)
        self.assertIsNone(self.outbound.pilot)
        self.assertIn("aborted", self.outbound.permission.fault)
        self.assertFalse(self.lower or self.winch or any(r.moved for r in self.rovers))

    def test_auto_infeasible_route_blocks_release(self):
        with patch.object(self.outbound, "plan", side_effect=ValueError("No route")):
            self.land_and_settle()
            self.until(lambda: self.outbound.permission.fault, 6)
        self.assertIn("No route", self.outbound.permission.fault)
        self.assertIsNone(self.outbound.pilot)
        self.assertIsNone(self.outbound.planning)
        self.assertFalse(self.lower or self.winch or any(r.moved for r in self.rovers))

    def test_auto_release_footprint_revokes_lowering(self):
        self.airborne_and_land()
        # An updated estimate no longer leaves room for the loaded rover.
        self.outbound.permission.lowering_margin_m = 0.99
        self.until(lambda: self.outbound.permission.fault, 0.5)
        self.assertIn("release footprint", self.outbound.permission.fault)
        self.until(lambda: not self.lower, 0.3)
        self.assertFalse(self.winch or any(r.moved for r in self.rovers))

    def test_auto_rearm_cancels_lowering(self):
        self.airborne_and_land()
        self.armed = True
        self.until(lambda: self.outbound.last_state.startswith("hold"), 0.5)
        self.until(lambda: not self.lower, 0.3)
        self.armed = False
        self.pins[0].current = Contacts(True, False, True)
        self.until(lambda: self.inbound.last_state.startswith("hold"), 0.5)
        self.assertFalse(self.winch or self.lower or any(r.moved for r in self.rovers))

    def test_auto_lost_contact_stops(self):
        self.airborne_and_land()
        self.pins[0].current = Contacts(True, False, True)
        self.until(lambda: self.rovers[0].moved, 2)
        self.pins[0].current = Contacts(True, False, False)
        self.until(lambda: self.rovers[0].stopped, 0.3)
        self.assertFalse(self.winch or self.lower or self.rovers[1].moved)
        self.assertIn("Lost support", self.outbound.last_state)

    def test_exchange(self):
        from payload.delivery import write_record

        release = Event()

        def slow_write(folder, record):
            if not release.wait(1.2):
                raise OSError("Writer blocked feedback")
            return write_record(folder, record)

        for rover in self.rovers:
            rover.image_period = 0.20
        with patch("payload.parking_node.write_record", slow_write):
            self.begin()
            self.until(lambda: self.outbound.saving is not None, 45)
            begin = self.inbound.last_imu
            self.until(lambda: self.inbound.last_imu - begin > 300_000_000, 1)
            self.assertTrue(self.rovers[0].stopped)
            self.assertFalse(self.inbound.active or self.inbound.pending_peer)
            self.assertIsNone(self.outbound.delivery.saved)
            release.set()
        self.until(lambda: self.inbound.active, 3)
        # A late duplicate release or prepare request must not move A
        # out of the spot B has just used to plan its turn.
        self.assertFalse(self.call(self.outbound, "released").success)
        self.assertFalse(self.call(self.outbound, "prepare").success)
        self.until(
            lambda: (
                self.rovers[1].stopped
                or any(n.last_state.startswith("hold") for n in (self.outbound, self.inbound))
            ),
            90,
        )
        self.assertTrue(self.outbound.delivery.saved, self.outbound.last_state)
        self.assertEqual(self.inbound.last_state, "aligned - drive stopped")
        self.assertTrue(all(r.stopped and r.moved and not r.cmd.any() for r in self.rovers))
        np.testing.assert_allclose(self.rovers[1].xy, DOCK[:2], atol=0.02)
        self.assertLess(abs(self.rovers[1].yaw), 0.10)

    def test_storage_error_never_releases_peer(self):
        with patch("payload.parking_node.write_record", side_effect=OSError("Storage full")):
            self.begin()
            self.until(lambda: self.outbound.last_state.startswith("hold"), 45)
        self.assertIn("Storage full", self.outbound.last_state)
        self.assertTrue(self.rovers[0].stopped)
        self.assertFalse(self.inbound.active or self.inbound.pending_peer)
        self.assertIsNone(self.outbound.delivery.saved)

    def test_arming_interrupts_both(self):
        self.assertFalse(self.call(self.inbound, "start").success)
        self.begin()
        self.until(lambda: self.rovers[0].moved, 2)
        self.armed = True
        self.until(lambda: self.rovers[0].stopped and self.inbound.waiting_since is None, 1)
        self.assertFalse(self.rovers[1].moved)
        self.assertFalse(self.rovers[0].cmd.any())
        self.assertIsNone(self.outbound.delivery.saved)
        self.assertFalse(self.call(self.outbound, "prepare").success)

    def test_waiting_rover_slip_at_handoff(self):
        self.begin()
        self.until(
            lambda: (
                self.inbound.pending_peer is not None
                or any(n.last_state.startswith("hold") for n in (self.outbound, self.inbound))
            ),
            45,
        )
        self.assertTrue(self.outbound.delivery.saved, self.outbound.last_state)
        self.assertIsNotNone(self.inbound.pending_peer, self.inbound.last_state)
        self.assertFalse(self.inbound.active)
        # One encoder shows a short displacement just after the relay
        # arrives. A normal reading before the next tick must not erase it.
        self.inbound.encoders(MotorState(left_encoder_count=100, right_encoder_count=100))
        self.inbound.encoders(MotorState())
        self.assertIn("Waiting rover moved", self.inbound.last_state)
        self.assertIsNone(self.inbound.pending_peer)
        self.assertFalse(self.call(self.inbound, "start").success)
        self.assertFalse(self.rovers[1].moved)

    def test_turning_while_waiting(self):
        self.assertTrue(self.call(self.inbound, "prepare").success)
        self.assertTrue(self.call(self.inbound, "start").success)
        message = Imu()
        self.rovers[1].stamp_imu(message)
        message.angular_velocity.z = 0.3
        self.rovers[1].sensors[0].publish(message)
        self.until(lambda: self.inbound.waiting_since is None, 1)
        self.assertIn("Waiting rover turned", self.inbound.last_state)
        self.assertFalse(self.rovers[1].moved)

    def test_live_status_and_hold_warning(self):
        # Even a slow console must not be needed to observe a drive phase.
        node = self.outbound
        seen = []
        self.source.create_subscription(
            String, node.status.topic_name, lambda msg: seen.append(msg.data), 1
        )
        self.until(lambda: node.status.get_subscription_count() == 1, 2)
        with patch.object(node, "get_logger") as logger:
            node.state("checking route")
            self.until(lambda: "checking route" in seen, 1)
            logger.return_value.info.assert_not_called()
            logger.return_value.warning.assert_not_called()
            node.stop("test abort")
            self.until(lambda: "hold - test abort" in seen, 1)
            logger.return_value.warning.assert_called_once_with("hold - test abort")
        self.assertFalse(any(rover.moved for rover in self.rovers))

    def test_prepare_with_missing_feedback(self):
        self.rovers[0].send_wheels = False
        self.until(lambda: time.monotonic() - self.outbound.counts[0] > 0.22, 1)
        result = self.call(self.outbound, "prepare")
        self.assertFalse(result.success)
        self.assertIn("encoder", result.message)
        self.assertIsNone(self.outbound.pilot)
        self.assertFalse(self.call(self.outbound, "released").success)
        self.assertFalse(self.rovers[0].moved)

    def test_detector_loss_before_release(self):
        self.assertTrue(self.call(self.outbound, "prepare").success)
        self.rovers[0].next_image = math.inf
        self.until(lambda: time.monotonic() - self.outbound.detector_time > 0.55, 2)
        result = self.call(self.outbound, "released")
        self.assertFalse(result.success)
        self.assertIn("detector", result.message)
        self.assertFalse(self.rovers[0].moved)

    def test_lost_encoders(self):
        self.begin()
        self.until(lambda: self.rovers[0].moved, 2)
        self.rovers[0].send_wheels = False
        self.until(lambda: self.rovers[0].stopped, 0.5)
        self.assertIn("encoder", self.outbound.last_state)
        self.assertIsNone(self.outbound.delivery.saved)
        self.assertFalse(self.rovers[1].moved)

    def test_second_encoder_publisher_stops_drive(self):
        self.begin()
        self.until(lambda: self.rovers[0].moved, 2)
        topic = self.outbound.get_namespace() + "/motor_state"
        other = self.source.create_publisher(MotorState, topic, qos_profile_sensor_data)
        try:
            self.until(lambda: self.rovers[0].stopped, 0.5)
            self.assertIn(f"one sensor publisher on {topic}", self.outbound.last_state)
            self.assertIsNone(self.outbound.delivery.saved)
            self.assertFalse(self.rovers[1].moved)
        finally:
            self.source.destroy_publisher(other)

    def test_changed_camera_after_motion_stops_drive(self):
        self.begin()
        self.until(lambda: self.rovers[0].moved, 2)
        info = deepcopy(self.outbound.inputs["camera"][1])
        info.k[0] *= 1.1
        self.outbound.receive("camera", info)
        self.until(lambda: self.rovers[0].stopped, 0.3)
        self.assertIn("calibration changed", self.outbound.last_state)
        self.assertIsNone(self.outbound.delivery.saved)
        self.assertFalse(self.rovers[1].moved)

    def test_abort_and_no_restart(self):
        self.begin()
        self.until(lambda: self.rovers[0].moved, 2)
        for n in (self.outbound, self.inbound):
            self.assertTrue(self.call(n, "abort").success)
        self.until(lambda: self.rovers[0].stopped, 1)
        self.assertFalse(self.call(self.outbound, "released").success)
        self.assertFalse(self.call(self.inbound, "start").success)
        self.assertFalse(self.rovers[1].moved)
        self.assertIsNone(self.outbound.delivery.saved)


if __name__ == "__main__":
    unittest.main()
