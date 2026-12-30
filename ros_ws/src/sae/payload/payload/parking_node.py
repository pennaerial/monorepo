"""One-shot, opt-in rover motion. PX4 is a read-only source of landing data."""

import ctypes
import json
import math
from collections import deque
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
from time import monotonic

import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import Vector3
from payload_interfaces.msg import MotorState
from px4_msgs.msg import SensorCombined, VehicleLandDetected, VehicleStatus
from rclpy.executors import ExternalShutdownException
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Imu
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger

from payload.camera_input import camera_signature
from payload.capture import capture_pose
from payload.delivery import write_record
from payload.delivery_node import DeliveryNode
from payload.dlz import SPAR_OFFSET, Landing, Survey
from payload.interlock import GroundCheck, check_message, confirm_peer
from payload.permission import MIN_CONTROL_INTERVAL_S, ContactPins, Permission
from payload.pilot import Calibration, Parking


def read_record(path):
    if not path:
        return None
    record = json.loads(Path(path).expanduser().read_text(encoding="utf8"))
    if not isinstance(record, dict):
        raise ValueError("Expected a saved parking record")
    return record


class ParkingNode(DeliveryNode):
    def __init__(self, returning=False, *, test_contacts=None):
        super().__init__("capture_approach" if returning else "delivery_parking")
        param = self.declare_parameter
        self.library = ctypes.CDLL(
            str(Path(param("pilot_library", "").value).expanduser().resolve(strict=True))
        )
        self.survey = Survey(json.loads(Path(param("survey", "").value).expanduser().read_text()))
        self.release = param("release_pose", [math.nan] * 3).value
        defaults = Calibration()
        geometry = defaults.geometry
        self.calibration = Calibration(
            (
                param("wheel_radius_m", geometry[0]).value,
                param("track_m", geometry[1]).value,
                param("axle_ahead_m", geometry[2]).value,
                param("ticks_per_turn", float(geometry[3])).value,
            ),
            param("vision_range_m", defaults.vision_range_m).value,
            tuple(param("dock_tolerance", list(defaults.dock_tolerance)).value),
            param("capture_range_m", defaults.capture_range_m).value,
            param("standard_lens", True).value,
            param("fallback_gap_m", defaults.fallback_gap_m).value,
            param("compact_delivery", False).value,
        )
        self.returning = returning
        self.parked = read_record(param("parked_record", "").value)
        self.peer = read_record(param("peer_record", "").value)
        self.exchange = param("exchange_id", "").value.strip()
        self.peer_id = param("peer_id", -1).value
        if returning != (self.parked is not None):
            raise ValueError("Only capture needs its own parked_record")
        if self.exchange:
            if self.peer_id < 0 or self.peer_id == self.delivery.payload_id:
                raise ValueError("Exchange needs distinct payload_id and peer_id")
            if returning and self.peer is not None:
                raise ValueError("Live capture must wait for a new peer handoff")
            if not returning and (self.peer is None or self.peer.get("payload_id") != self.peer_id):
                raise ValueError("Delivery needs the waiting peer's record")
        self.simulation = (
            param("simulation_only", False).value or self.get_parameter("use_sim_time").value
        )
        self.enabled = param("enable_drive", False).value
        mission = read_record(param("mission_file", "").value)
        if self.enabled and not self.simulation and not mission:
            raise ValueError("Field drive requires an automatic mission and mechanism contacts")
        if test_contacts is not None and not self.simulation:
            raise ValueError("Synthetic contacts are limited to simulation")
        self.permission = self.contacts = None
        self.aligned = False
        self.lower = self.winch = None
        if mission:
            self.permission = Permission(
                mission,
                self.delivery.payload_id,
                returning,
                self.calibration.geometry,
                self.parked if returning else self.peer,
                self.exchange,
            )
            if self.enabled:
                if self.simulation and test_contacts is None:
                    raise ValueError("Simulation requires isolated contact inputs")
                self.contacts = (
                    test_contacts
                    if self.simulation
                    else ContactPins(param("contact_pins", [-1, -1, -1]).value)
                )
        self.ground = GroundCheck()
        self.pilot = None
        self.active = False
        self.started = False
        self.waiting_since = None
        self.pending_peer = None
        self.sequence = 0
        self.imu = deque(maxlen=100)
        self.counts = None
        self.image = None
        self.last_image = 0
        self.detector_time = None
        self.calibration_at_start = None
        self.imu_origin = None
        self.last_imu = -1
        self.last_state = ""
        # The native planner releases the GIL. Keep the single ROS executor
        # available to process feedback even on a long search. This worker
        # is also used for storage, after the maneuver is complete.
        self.worker = ThreadPoolExecutor(max_workers=1, thread_name_prefix="parking")
        self.planning = None
        self.saving = None
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.target = (
            self.create_publisher(Vector3, "/payload/wheel_target", qos) if self.enabled else None
        )
        if self.enabled and self.simulation and self.target.topic_name == "/payload/wheel_target":
            raise ValueError("Remap simulated wheel targets to an isolated test topic")
        self.status = self.create_publisher(String, "~/status", 1)
        for kind, topic, key in (
            (VehicleLandDetected, "/fmu/out/vehicle_land_detected", "land"),
            (VehicleStatus, "/fmu/out/vehicle_status_v1", "status"),
        ):
            self.subscribe_sensor(kind, topic, lambda msg, k=key: self.receive(k, msg), qos)
        self.subscribe_sensor(MotorState, "/motor_state", self.encoders, qos)
        self.subscribe_sensor(Imu, "/imu", self.gyro, qos)
        if self.permission and self.enabled:
            self.subscribe_sensor(
                SensorCombined, "/fmu/out/sensor_combined", self.aircraft_imu, qos
            )
            self.lower = self.create_publisher(Bool, "~/ready_to_lower", qos)
            self.winch = self.create_publisher(Bool, "~/ready_to_winch", qos)
            self.permission_outputs()
        else:
            self.create_service(Trigger, "~/prepare", self.prepare)
            self.create_service(Trigger, "~/start" if returning else "~/released", self.start)
        if returning:
            if self.exchange:
                self.create_subscription(String, "~/handoff", self.handoff, 1)
        else:
            self.saved = self.create_publisher(String, "~/parked", 1)
        self.create_service(Trigger, "~/abort", self.abort)
        # First use of rclpy logging can scan the import paths. Do this at
        # startup, before preparation has to service the gyro watchdog.
        self.get_logger().info(
            "Waiting for aircraft and rover feedback"
            if self.enabled
            else "Planning only, motor output disabled"
        )
        self.last_control = 0
        self.create_timer(0.025, self.control)

    def state(self, message):
        if message != self.last_state:
            self.last_state = message
            self.status.publish(String(data=message))
            # Console and disk logging can block the same thread that samples
            # the gyro. Keep live phase updates on ~/status. stop() inhibits
            # the drive before it reports a hold, so log that reason by default.
            if message.startswith("hold - "):
                self.get_logger().warning(message)
            else:
                self.get_logger().debug(message)

    def aircraft_imu(self, msg):
        self.permission.imu.update(msg, monotonic())
        if self.permission.imu.reason and (self.pilot or self.planning is not None):
            self.stop(self.permission.imu.reason)

    def receive(self, key, msg):
        now = monotonic()
        monitoring = self.pilot is not None or self.planning is not None
        if key == "camera" and monitoring and self.enabled:
            try:
                if camera_signature(msg) != self.calibration_at_start:
                    raise ValueError("Camera stream or calibration changed during maneuver")
            except ValueError as exc:
                self.stop(str(exc))
                return
        if self.permission:
            self.permission.flight.receive(key, msg, now)
        self.ground.receive(key, msg, now)
        super().receive(key, msg)
        if monitoring and self.ground.failure:
            self.stop(self.ground.failure)

    def encoders(self, msg):
        self.counts = monotonic(), (msg.left_encoder_count, msg.right_encoder_count)
        if self.permission:
            self.permission.rover.wheels(*self.counts)
        if self.waiting_since is not None or self.saving:
            radius, _, _, ticks_per_turn = self.calibration.geometry
            drift = max(abs(a - b) for a, b in zip(self.counts[1], self.waiting_ticks))
            limit_m = 0.002 if self.saving else 0.01
            if drift * math.tau * radius / ticks_per_turn > limit_m:
                self.stop("Rover moved during save" if self.saving else "Waiting rover moved")

    def gyro(self, msg):
        stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
        rates = (msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z)
        if msg.angular_velocity_covariance[0] < 0 or not math.hypot(*rates) <= 3:
            self.imu.clear()
            if self.permission:
                self.permission.rover.gyro(monotonic(), (math.inf,))
            if self.pilot or self.planning is not None:
                self.stop("Invalid gyro update")
            return
        if stamp == self.last_imu:
            return
        now = monotonic()
        # The IMU uses time since ESP boot. Compare elapsed times, never absolute epochs.
        error = ""
        if stamp <= 0 or stamp < self.last_imu:
            error = "Gyro clock reset or invalid timestamp"
        elif self.last_imu > 0 and stamp - self.last_imu > 180_000_000:
            error = f"Gyro source gap of {(stamp - self.last_imu) / 1e6:.1f} ms"
        elif self.imu_origin is not None:
            source_ns, receipt = self.imu_origin
            skew_s = (now - receipt) - (stamp - source_ns) / 1e9
            if abs(skew_s) > 0.18:
                error = f"Gyro clock drift or changing delay of {skew_s * 1e3:.1f} ms"
        self.last_imu = stamp
        if error:
            self.imu.clear()
            self.imu_origin = None
            if self.permission:
                self.permission.rover.gyro(now, (math.inf,))
            if self.pilot or self.planning is not None:
                self.stop(error)
            return
        if self.imu_origin is None:
            self.imu_origin = stamp, now
        if self.permission:
            self.permission.rover.gyro(now, rates)
        if self.saving and math.hypot(*rates) > 0.06:
            self.stop("Rover turned during save")
            return
        if self.waiting_since is not None and abs(msg.angular_velocity.z) > 0.06:
            self.stop("Waiting rover turned")
            return
        self.imu.append((now, msg.angular_velocity.z))

    def on_tags(self, msg):
        try:
            now = monotonic()
            stamp, info = self.camera_frame(msg, now)
            if stamp <= self.last_image:
                return
            self.last_image = stamp
            self.detector_time = now
            if self.permission:
                age = (self.get_clock().now().nanoseconds - stamp) / 1e9
                self.permission.frames.observe(stamp, now, age)
            if not self.active:
                if self.permission and self.pilot and (not self.returning or self.aligned):
                    p, h, ids = capture_pose(
                        self.camera,
                        msg.detections,
                        info.k,
                        info.d,
                        self.release[:2],
                        self.release[2],
                    )
                    err = np.r_[
                        p[:2] + SPAR_OFFSET - self.release[:2],
                        math.remainder(h - self.release[2], math.tau),
                    ]
                    limit = self.calibration.dock_tolerance if self.aligned else (0.04, 0.04, 0.14)
                    self.permission.observe_dock(
                        stamp,
                        now - age,
                        0 <= age <= 0.15 and 21 in ids and bool((np.abs(err) <= limit).all()),
                    )
                return
            pose = (
                capture_pose(
                    self.camera,
                    msg.detections,
                    info.k,
                    info.d,
                    self.pilot.xy,
                    self.pilot.yaw,
                    delivery=self.pilot.front_track,
                )
                if self.returning or self.pilot.tracker
                else self.camera.pose(msg.detections, info.k, info.d)
            )
            self.image = (stamp, *pose)
        except (ValueError, cv2.error, np.linalg.LinAlgError):
            self.image = None
            if self.permission:
                self.permission.dock_views.clear()

    def plan(self, plane, peer):
        return Parking(
            self.library,
            self.survey,
            self.delivery,
            plane,
            self.release,
            parked=self.parked,
            peer=peer,
            simulation=self.simulation,
            calibration=self.calibration,
        )

    def accept_plan(self, pilot, plane, now):
        """Only the ROS executor may install a plan, after checking live inputs."""
        if self.returning and self.peer:
            confirm_peer(self.peer, pilot, plane)
        self.pilot = pilot
        if self.enabled:
            self.check(now)
            self.calibration_at_start = camera_signature(self.fresh("camera", now))
            self.require_feedback(now)
        self.state("prepared" if self.enabled else "plan only - drive disabled")

    def prepare(self, request, response):
        if self.started:
            response.message = (
                "One maneuver per process. Check the physical pose before restarting."
            )
            return response
        self.pilot = None
        self.ground.clear()
        try:
            now = monotonic()
            self.ground.check(now)
            plane = self.aircraft(now)
            pilot = self.plan(plane, self.peer)
            self.accept_plan(pilot, plane, monotonic())
            response.message = f"Target east/north [m] {pilot.landing.enu(pilot.target)}"
            if not self.enabled:
                response.message = "Plan only, drive disabled. " + response.message
            response.success = True
        except ValueError as exc:
            response.message = str(exc)
            self.stop(str(exc))
        return response

    def require_feedback(self, now):
        if not self.counts or not 0 <= now - self.counts[0] <= 0.18:
            raise ValueError("Missing encoder update")
        if not self.imu or not 0 <= now - self.imu[-1][0] <= 0.18:
            raise ValueError("Missing gyro update")

    def feedback(self, now):
        self.require_feedback(now)
        rates = [z for t, z in self.imu if now - t <= 0.18]
        ticks = self.counts[1]
        self.counts = None
        self.imu.clear()
        return ticks, sum(rates) / len(rates)

    def check(self, now):
        if self.enabled:
            self.check_sources()
        self.ground.check(now)
        plane = self.aircraft(now)
        self.pilot.check_aircraft(now, plane)
        if self.detector_time is None or not 0 <= now - self.detector_time <= 0.5:
            raise ValueError("Missing recent detector frames")
        if self.get_parameter("use_sim_time").value and not self.simulation:
            raise ValueError("Simulation clock changed")
        if self.enabled and (
            self.target.get_subscription_count() != 1
            or self.count_publishers(self.target.topic_name) != 1
        ):
            raise ValueError("Need exactly one wheel target publisher and one receiver")
        return plane

    def start(self, request, response):
        if not self.enabled or self.started or self.pilot is None:
            response.message = "Need enable_drive, successful prepare and an unused drive"
            return response
        try:
            now = monotonic()
            self.check(now)
            self.fresh("camera", now)
            ticks, gyro = self.feedback(now)
            if not abs(gyro) <= 0.06:
                raise ValueError("Rover is turning or IMU is invalid")
            self.started = True
            if self.returning and self.exchange:
                self.waiting_since = now
                self.last_control = now
                self.waiting_ticks = ticks
                self.state("waiting for confirmed delivery")
            else:
                self.begin()
            response.success = True
            response.message = self.last_state
        except ValueError as exc:
            self.stop(str(exc))
            response.message = str(exc)
        return response

    def begin(self):
        self.waiting_since = None
        self.pending_peer = None
        self.last_control = self.permission.frames.tick_s if self.permission else monotonic()
        self.imu.clear()
        self.counts = None
        self.image = None
        self.delivery.samples.clear()
        self.active = True
        self.sequence = 1
        self.target.publish(Vector3(z=1.0))
        self.state(self.pilot.phase)

    def handoff(self, msg):
        if self.waiting_since is None or self.pending_peer is not None:
            return
        try:
            now = monotonic()
            if now - self.waiting_since > 60:
                raise ValueError("Exchange timed out")
            plane = self.check(now)
            packet = json.loads(msg.data)
            record = check_message(packet, self.exchange, self.delivery.payload_id, self.peer_id)
            if self.permission and record.get("attempt_id") != self.permission.attempt:
                raise ValueError("Wrong mission handoff")
            if packet.get("waiting_record") != self.parked:
                raise ValueError("Delivery planned against a different waiting pose")
            confirm_peer(record, self.pilot, plane, after_us=self.ground.reference)
            # The relay cannot authorize motion on its own. Wait for both
            # local sensors to confirm rest after the handoff arrives.
            self.pending_peer = now, record
        except (ValueError, TypeError) as exc:
            self.stop(str(exc))

    def stop(self, reason=""):
        if self.planning is not None:
            # cancel() cannot interrupt an active C++ call. Drop the future
            # too, so a late result can never install a pilot after an abort.
            self.planning.cancel()
            self.planning = None
        if self.saving:
            self.saving[2].cancel()
            self.saving = None
        if self.permission and self.enabled:
            self.permission.fault = reason or "One-shot drive complete"
            self.permission_outputs()
        self.aligned = False
        if self.active:
            self.target.publish(Vector3())
        self.active = False
        self.waiting_since = None
        self.pending_peer = None
        self.pilot = None
        self.ground.clear()
        if reason:
            self.state("hold - " + reason)

    def abort(self, request, response):
        self.stop("aborted")
        response.success = True
        response.message = "Drive stopped"
        return response

    def permission_outputs(self, *, lower=False, winch=False):
        # Inputs to a separate mechanism controller. Neither output moves a servo.
        if self.lower is not None:
            self.lower.publish(Bool(data=lower))
            self.winch.publish(Bool(data=winch))

    def automatic(self, now):
        gate = self.permission
        if gate.fault:
            self.permission_outputs()
            return False
        try:
            plane = self.aircraft(now)
            landing = Landing(self.survey, plane, self.delivery)
            if not gate.check_aircraft(self.ground, landing, now):
                self.state("checking stationary aircraft")
                self.permission_outputs()
                return False
            if not self.started and not gate.frames.ready(now):
                self.permission_outputs()
                if gate.allow_lower or gate.released:
                    detail = gate.frames.timing_failure(now)
                    raise ValueError(f"Camera stream interrupted during release ({detail})")
                self.state("waiting for 5 Hz of usable camera frames at drive ticks")
                return False
            if self.pilot is None:
                self.permission_outputs()
                self.require_feedback(now)
                if self.planning is None:
                    self.ground.clear()
                    self.ground.check(now)
                    self.calibration_at_start = camera_signature(self.fresh("camera", now))
                    self.planning = self.worker.submit(self.plan, plane, self.peer)
                    self.state("checking route")
                elif self.planning.done():
                    self.accept_plan(self.planning.result(), plane, now)
                    self.planning = None
                # A separate timer tick checks the permission inputs after
                # acceptance, even if the plan took less than a single tick.
                return False
            self.check(now)
            inputs = self.contacts.read()
            if not self.started:
                gate.check_lowering(landing, self.pilot.dock[:2], self.ground.inputs["gps"][1].eph)
                ready = gate.sample(now, inputs)
                lower = gate.allow_lower and gate.rover.quiet(now)
                self.permission_outputs(lower=lower)
                if ready:
                    reply = self.start(None, Trigger.Response())
                    if not reply.success:
                        raise ValueError(reply.message)
                else:
                    self.state(
                        "ready to lower"
                        if lower
                        else "waiting for clear mechanism and stationary rover"
                    )
                return False
            gate.require_clear(now, inputs)
            if self.aligned:
                # The last drive tick consumed its encoder and gyro samples.
                # Check receipt times without reusing them as fresh feedback.
                if not gate.rover.fresh(now):
                    raise ValueError("Missing stopped-rover feedback")
                self.fresh("camera", now)
                ready = gate.frames.ready(now) and gate.winch_ready(now)
                self.permission_outputs(winch=ready)
                self.state("ready to winch" if ready else "aligned - checking rest and spar")
                return False
            self.permission_outputs()
            return True
        except (ValueError, OSError, OverflowError, RuntimeError) as exc:
            if (
                self.pilot is not None
                or self.planning is not None
                or self.started
                or gate.fault
                or gate.flight.fault
            ):
                self.stop(str(exc))
            else:
                self.ground.clear()
                gate.reset_wait()
                self.permission_outputs()
                self.state("waiting - " + str(exc))
            return False

    def save_parked(self, now, ticks):
        self.target.publish(Vector3())
        self.active = False
        self.waiting_ticks = ticks
        record = self.pilot.record(
            now, attempt_id=self.permission.attempt if self.permission else None
        )
        self.saving = now, record, self.worker.submit(write_record, self.directory, record)
        self.state("parked - saving coordinates")

    def finish_save(self, now):
        # Storage can stall on an SD card. The ROS executor must keep servicing sensors.
        start, record, future = self.saving
        self.check(now)
        if now - start > 1.5:
            raise ValueError("Parking save timed out before handoff")
        if now - start > 0.18:
            self.require_feedback(now)
        if not future.done() or not self.counts or not self.imu:
            return
        if min(self.counts[0], self.imu[-1][0]) <= start:
            return
        path = future.result()
        self.delivery.saved = path
        self.saving = None
        packet = dict(
            exchange_id=self.exchange,
            waiting_id=self.peer_id,
            waiting_record=self.peer,
            parked=record,
        )
        self.stop()
        self.saved.publish(String(data=json.dumps(packet, allow_nan=False)))
        self.state(f"parked - saved {path}")

    def control(self):
        if self.permission and self.enabled:
            now = monotonic()
            self.permission.frames.poll(now)
            if not self.automatic(now):
                return
        if self.pilot is None:
            return
        now = monotonic()
        if self.saving:
            try:
                self.finish_save(now)
            except (OSError, ValueError, OverflowError, RuntimeError) as exc:
                self.stop(str(exc))
            return
        interval = now - self.last_control
        # Poll more often than the control rate. An early timer or a callback
        # arriving just after it cannot consume the same feedback twice.
        if interval < MIN_CONTROL_INTERVAL_S:
            return
        try:
            if not self.active and self.waiting_since is None:
                self.last_control = now
                self.ground.check(now)
                self.pilot.check_aircraft(now, self.aircraft(now))
                return
            plane = self.check(now)
            if interval > 0.22:
                raise ValueError("Control deadline missed")
            if interval < 0.18 and (self.counts is None or not self.imu):
                return
            after_handoff = (
                self.pending_peer is not None
                and self.counts is not None
                and self.imu
                and min(self.counts[0], self.imu[-1][0]) > self.pending_peer[0]
            )
            ticks, gyro = self.feedback(now)
            self.last_control = now
            if self.waiting_since is not None:
                if now - self.waiting_since > 60:
                    raise ValueError("Exchange timed out")
                if after_handoff:
                    record = self.pending_peer[1]
                    confirm_peer(record, self.pilot, plane, after_us=self.ground.reference)
                    if self.permission and not self.permission.frames.ready(now):
                        detail = self.permission.frames.timing_failure(now)
                        raise ValueError(f"Camera stream too slow for capture ({detail})")
                    self.pilot = self.plan(plane, record)
                    self.fresh("camera", now)
                    self.begin()
                return
            vision, self.image = self.image, None
            age = (self.get_clock().now().nanoseconds - vision[0]) / 1e9 if vision else 0
            pilot = self.pilot
            left, right = pilot.step(now, ticks, gyro, plane, vision, age)
            if pilot.phase == "hold":
                raise ValueError(pilot.reason)
            if pilot.ready:
                if self.permission and self.returning:
                    self.target.publish(Vector3())
                    self.active = False
                    self.aligned = True
                    self.permission.dock_views.clear()
                    self.state("aligned - drive stopped")
                    return
                if self.returning:
                    self.stop()
                    self.state("aligned - drive stopped")
                else:
                    self.save_parked(now, ticks)
                return
            self.sequence += 1
            self.target.publish(Vector3(x=left, y=right, z=float(self.sequence)))
            self.state(pilot.phase)
        except (ValueError, OSError, OverflowError) as exc:
            self.stop(str(exc))

    def destroy_node(self):
        self.worker.shutdown(wait=False, cancel_futures=True)
        if self.contacts:
            self.contacts.close()
        return super().destroy_node()


def main(args=None, *, returning=False):
    rclpy.init(args=args)
    node = None
    try:
        node = ParkingNode(returning=returning)
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node:
            if rclpy.ok():
                node.stop()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def capture_main(args=None):
    main(args, returning=True)
