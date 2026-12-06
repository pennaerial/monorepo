"""Camera acquisition, timestamped pose matching and bounded detector execution.

Projection and mine association belong to minemap.py. This component never sends
flight commands; SearchMode decides how to respond to waiting, stale or failed input.
"""

import math
import multiprocessing as mp
import os
import queue
import signal
import threading
import time
from bisect import bisect_left
from dataclasses import dataclass
from itertools import islice

import numpy as np
from px4_msgs.msg import TimesyncStatus, VehicleAttitude, VehicleLocalPosition
from pydantic import BaseModel, ConfigDict, Field, PositiveFloat
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import CameraInfo, Image

from iarc_flight.detection import SimMineDetector
from iarc_flight.minemap import FrameContext, PixelDetection
from iarc_flight.runtime.gps import PX4_QOS


class PerceptionConfig(BaseModel):
    """Flat mission settings for camera health, synchronization and bounded work."""

    model_config = ConfigDict(extra="forbid", allow_inf_nan=False)
    image_topic: str = "camera"
    camera_info_topic: str = "camera_info"
    camera_timeout: PositiveFloat = 10.0
    pose_timeout: PositiveFloat = 2.0
    pose_history_seconds: PositiveFloat = 2.0
    pose_max_gap: PositiveFloat = 0.2
    detector_startup_timeout: PositiveFloat = 30.0
    detector_timeout: PositiveFloat = 5.0
    max_detections: int = Field(default=256, gt=0, le=4096)
    fusion_batch_size: int = Field(default=32, gt=0, le=4096)
    fusion_time_budget: PositiveFloat = 0.002
    use_sim_clock: bool = True
    px4_dds_time_sync: bool = False  # SITL launch disables UXRCE_DDS_SYNCT.


@dataclass(frozen=True)
class PerceptionStatus:
    state: str  # starting, waiting, ready, stale, failed, stopped
    reason: str


class PlaceholderDetector:
    """Replace this factory with image-based mine recognition; no ground truth is read."""

    name = "placeholder"
    available = False

    def detect(self, image, context: FrameContext) -> list[PixelDetection]:
        """TODO: return mine pixel centres and scores from the input image."""
        return []


def _detect_frames(requests, results, ready, detector_factory, max_detections):
    """Own the detector in a killable process and cap each result before IPC."""
    signal.signal(signal.SIGINT, signal.SIG_IGN)
    parent = mp.parent_process()

    def exit_with_parent():
        """Avoid leaving an idle detector behind if the mission process is killed."""
        while parent is not None and parent.is_alive():
            time.sleep(0.25)
        os._exit(0)

    threading.Thread(target=exit_with_parent, daemon=True).start()
    try:
        detector = detector_factory()
        ready.set()
        while True:
            image, context = requests.get()
            detections = list(islice(detector.detect(image, context), max_detections + 1))
            if any(not isinstance(d, PixelDetection) for d in detections):
                raise ValueError("Detector must return PixelDetection objects")
            detections = [
                PixelDetection(float(d.u), float(d.v), float(d.confidence)) for d in detections
            ]
            results.put((detections[:max_detections], len(detections) > max_detections, None))
    except Exception as exc:
        results.put(([], False, f"{type(exc).__name__}: {exc}"))


class DetectorWorker:
    """One in-flight image, bounded IPC queues, and explicit process termination."""

    def __init__(self, detector_factory, max_detections):
        """Start a dedicated detector process; initialize the model inside that process."""
        context = mp.get_context("spawn")
        self.requests, self.results = context.Queue(maxsize=1), context.Queue(maxsize=1)
        self.initialized = context.Event()
        self.process = context.Process(
            target=_detect_frames,
            args=(self.requests, self.results, self.initialized, detector_factory, max_detections),
            daemon=True,
        )
        self.process.start()
        self.stopped = False

    def ready(self) -> bool:
        """Report that process imports and detector construction have finished."""
        return self.initialized.is_set()

    def submit(self, image, context) -> bool:
        """Queue an image without serializing a large ROS image on the flight thread."""
        try:
            self.requests.put_nowait((image, context))
            return True
        except queue.Full:
            return False

    def poll(self):
        """Collect a completed bounded result without waiting for the detector."""
        try:
            return self.results.get_nowait()
        except queue.Empty:
            return None

    def alive(self) -> bool:
        """Report unexpected worker death while a frame is in flight."""
        return self.process.is_alive()

    def stop(self) -> None:
        """Terminate even a hung detector with at most two short joins."""
        if self.stopped:
            return
        self.stopped = True
        if self.process.is_alive():
            self.process.terminate()
        self.process.join(timeout=0.05)
        if self.process.is_alive():
            self.process.kill()
            self.process.join(timeout=0.05)
        for channel in (self.requests, self.results):
            channel.cancel_join_thread()
            channel.close()


class PoseHistory:
    """Bounded timestamped position/attitude history; no nearest-pose fallback."""

    def __init__(self, seconds=2.0, max_gap=0.2):
        """Keep enough telemetry for delayed images with bounded interpolation gaps."""
        self.seconds, self.max_gap = seconds, max_gap
        self.positions, self.attitudes = [], []

    def clear(self) -> None:
        """Discard history when its time/frame registration changes."""
        self.positions.clear()
        self.attitudes.clear()

    def add(self, samples, stamp, values) -> bool:
        """Insert a finite, nonduplicate sample and bound history by age and count."""
        values = np.asarray(values, dtype=float)
        if not math.isfinite(stamp) or not np.all(np.isfinite(values)):
            return False
        index = bisect_left([p[0] for p in samples], stamp)
        if index < len(samples) and samples[index][0] == stamp:
            return False
        newest = not samples or stamp > samples[-1][0]
        samples.insert(index, (stamp, values))
        cutoff = samples[-1][0] - self.seconds
        while samples and (samples[0][0] < cutoff or len(samples) > 512):
            samples.pop(0)
        return newest

    def _interpolate(self, samples, stamp, attitude=False):
        """Interpolate bracketing samples; reject extrapolation and large gaps."""
        index = bisect_left([p[0] for p in samples], stamp)
        if index < len(samples) and abs(samples[index][0] - stamp) < 1e-6:
            return samples[index][1]
        if index == 0 or index == len(samples):
            return None
        (t0, a), (t1, b) = samples[index - 1], samples[index]
        if t1 - t0 > self.max_gap:
            return None
        fraction = (stamp - t0) / (t1 - t0)
        if not attitude:
            return a + fraction * (b - a)
        # Shortest-arc quaternion SLERP, with a stable near-identical fallback.
        dot = float(a @ b)
        if dot < 0:
            b, dot = -b, -dot
        if dot > 0.9995:
            q = a + fraction * (b - a)
        else:
            angle = math.acos(np.clip(dot, -1, 1))
            q = math.sin((1 - fraction) * angle) * a + math.sin(fraction * angle) * b
        return q / np.linalg.norm(q)

    def sample(self, stamp):
        """Return exposure-time NED position and body attitude only when both match."""
        position = self._interpolate(self.positions, stamp)
        attitude = self._interpolate(self.attitudes, stamp, attitude=True)
        return (position, attitude) if position is not None and attitude is not None else None


class Perception:
    """Manage sensor health and detection; delegate all map processing to MineMap."""

    def __init__(
        self,
        node,
        vehicle,
        config,
        mine_map,
        detector_factory=SimMineDetector,
        worker_factory=None,
        wall_time=time.monotonic,
    ):
        """Connect dependencies; defer subscriptions and worker startup until start()."""
        self.node, self.vehicle, self.config, self.mine_map = node, vehicle, config, mine_map
        self.detector_factory = detector_factory
        self.worker_factory = worker_factory or DetectorWorker
        self.wall_time = wall_time
        self.running = False
        self.clock_time = None

    def start(self) -> None:
        """Reset health/history and subscribe to camera, PX4 telemetry and time sync."""
        if self.running:
            return
        self.running = True
        self.history = PoseHistory(self.config.pose_history_seconds, self.config.pose_max_gap)
        self.clock_time = self.offset_us = self.offset_received = None
        self.position_received = self.attitude_received = self.usable_received = None
        self.info = self.latest_frame = self.job = None
        self.frame_reset = None
        self.fatal_error = None
        self.sync_reason = "Waiting for calibrated images and timestamped pose"
        self.last_submitted_stamp = -math.inf
        self.frames_received = self.frames_processed = self.frames_dropped = 0
        self.detection_errors = self.truncated_frames = 0
        self.worker_started = self.wall_time()
        self.worker_ready_at = None
        self.worker = self.worker_factory(self.detector_factory, self.config.max_detections)
        self.subscriptions = []
        for message_type, topic, callback, qos in (
            (Image, self.config.image_topic, self._on_image, qos_profile_sensor_data),
            (CameraInfo, self.config.camera_info_topic, self._on_info, qos_profile_sensor_data),
            (
                VehicleLocalPosition,
                self.vehicle.px4_transport_path("out/vehicle_local_position_v1"),
                self._on_position,
                PX4_QOS,
            ),
            (
                VehicleAttitude,
                self.vehicle.px4_transport_path("out/vehicle_attitude"),
                self._on_attitude,
                PX4_QOS,
            ),
        ):
            self.subscriptions.append(
                self.node.create_subscription(message_type, topic, callback, qos)
            )
        if self.config.use_sim_clock:
            self.subscriptions.append(
                self.node.create_subscription(
                    Clock, "/clock", self._on_clock, qos_profile_sensor_data
                )
            )
        if self.config.use_sim_clock and self.config.px4_dds_time_sync:
            self.subscriptions.append(
                self.node.create_subscription(
                    TimesyncStatus,
                    self.vehicle.px4_transport_path("out/timesync_status"),
                    self._on_timesync,
                    PX4_QOS,
                )
            )

    def _on_clock(self, message) -> None:
        """Track Gazebo time without allowing delayed messages to move it backwards."""
        if self.running:
            stamp = message.clock.sec + message.clock.nanosec * 1e-9
            if self.clock_time is None or stamp >= self.clock_time:
                self.clock_time = stamp

    def _on_timesync(self, message) -> None:
        """Undo DDS's agent-time shift using PX4's published DDS offset (microseconds)."""
        if not self.running or message.source_protocol != TimesyncStatus.SOURCE_PROTOCOL_DDS:
            return
        offset = int(message.estimated_offset)
        if (
            self.offset_us is not None
            and abs(offset - self.offset_us) * 1e-6 > self.config.pose_max_gap
        ):
            self.history.clear()  # Never interpolate across a large offset correction.
        self.offset_us, self.offset_received = offset, self.wall_time()

    def _sensor_now(self):
        """Return image-clock time: Gazebo in SITL, ROS epoch time on hardware."""
        if self.config.use_sim_clock:
            return self.clock_time
        return self.node.get_clock().now().nanoseconds * 1e-9

    def _pose_stamp(self, message):
        """Convert sample time and reject missing/stale clock registration."""
        stamp_us = int(message.timestamp_sample)
        if stamp_us <= 0:
            return None
        if self.config.use_sim_clock and self.config.px4_dds_time_sync:
            if self.offset_received is None or self.wall_time() - self.offset_received > 5:
                self.sync_reason = "Waiting for fresh PX4 DDS time synchronization"
                return None
            stamp_us += self.offset_us
        stamp, now = stamp_us * 1e-6, self._sensor_now()
        if (
            now is None
            or not -self.config.pose_max_gap <= now - stamp <= self.config.pose_history_seconds
        ):
            self.sync_reason = "PX4 sample timestamps do not match the image clock"
            return None
        return stamp

    def _on_position(self, message) -> None:
        """Buffer valid NED positions and reject estimator frame resets."""
        if not self.running or not message.xy_valid or not message.z_valid:
            return
        reset = (message.xy_reset_counter, message.z_reset_counter)
        if self.frame_reset is not None and reset != self.frame_reset:
            self._fail("PX4 local position frame reset; map registration is no longer valid")
            return
        self.frame_reset = reset
        stamp = self._pose_stamp(message)
        if stamp is not None and self.history.add(
            self.history.positions, stamp, [message.x, message.y, message.z]
        ):
            self.position_received = self.wall_time()

    def _on_attitude(self, message) -> None:
        """Normalize and buffer timestamped body-to-NED attitude quaternions."""
        if not self.running:
            return
        q = np.asarray(message.q, dtype=float)
        norm = np.linalg.norm(q)
        if not np.all(np.isfinite(q)) or norm < 1e-9:
            return
        stamp = self._pose_stamp(message)
        if stamp is not None and self.history.add(self.history.attitudes, stamp, q / norm):
            self.attitude_received = self.wall_time()

    def _on_info(self, message) -> None:
        """Keep usable rectilinear camera intrinsics; reject uncorrected distortion."""
        if not self.running:
            return
        self.info = None
        if (
            message.width > 0
            and message.height > 0
            and len(message.k) == 9
            and np.all(np.isfinite(message.k))
            and message.k[0] > 0
            and message.k[4] > 0
            and abs(np.linalg.det(np.asarray(message.k).reshape(3, 3))) > 1e-12
        ):
            if not np.all(np.isfinite(message.d)) or any(abs(d) > 1e-9 for d in message.d):
                self.sync_reason = "Camera images must be rectified before perception"
                self.info = None
            else:
                self.info = message

    def _on_image(self, image) -> None:
        """Keep only the newest calibrated image; pose matching waits for bracketing data."""
        if not self.running:
            return
        self.frames_received += 1
        info = self.info
        if info is None or (image.width, image.height) != (info.width, info.height):
            self.frames_dropped += 1
            return
        stamp = image.header.stamp.sec + image.header.stamp.nanosec * 1e-9
        now = self._sensor_now()
        if (
            now is None
            or stamp <= self.last_submitted_stamp
            or not -self.config.pose_max_gap <= now - stamp <= self.config.pose_history_seconds
        ):
            self.frames_dropped += 1
            self.sync_reason = "Image timestamp is old, out of order, or in a different clock"
            return
        if self.latest_frame is not None:
            self.frames_dropped += 1
        self.latest_frame = (image, stamp, tuple(info.k), self.wall_time())

    def _fail(self, reason) -> None:
        """Latch one visible failure and terminate detector work without retry loops."""
        if self.fatal_error is None:
            self.fatal_error = reason
            self.detection_errors += 1
            self.node.get_logger().error(f"Perception failed: {reason}")

    @property
    def status(self) -> PerceptionStatus:
        """Distinguish startup waiting, healthy input, lost streams and worker failures."""
        if not self.running:
            return PerceptionStatus("stopped", "Perception stopped")
        if self.fatal_error:
            return PerceptionStatus("failed", self.fatal_error)
        if not self.worker.ready():
            return PerceptionStatus("starting", "Initializing mine detector")
        now = self.wall_time()
        if self.usable_received is None:
            return PerceptionStatus("waiting", self.sync_reason)
        if now - self.usable_received > self.config.camera_timeout:
            return PerceptionStatus("stale", "No synchronized camera frames within camera_timeout")
        if any(
            t is None or now - t > self.config.pose_timeout
            for t in (self.position_received, self.attitude_received)
        ):
            return PerceptionStatus("stale", "Position or attitude stream is stale")
        if self.frames_processed == 0:
            return PerceptionStatus("waiting", "Waiting for first mine detector result")
        return PerceptionStatus("ready", "Synchronized camera and pose available")

    def update(self) -> None:
        """Poll detection, budget map fusion, and submit at most one synchronized image."""
        if not self.running or self.fatal_error:
            return
        result = self.worker.poll()
        if result is not None:
            detections, truncated, error = result
            if error:
                self._fail(f"Detector error: {error}")
                return
            if self.job is None:
                self._fail("Detector returned a result without an active frame")
                return
            context, _ = self.job
            self.job = None
            self.frames_processed += 1
            self.truncated_frames += int(truncated)
            try:
                self.mine_map.start_frame(context, detections)
            except (ValueError, np.linalg.LinAlgError) as exc:
                self._fail(f"Invalid projection context: {exc}")
                return
        if self.job is not None and self.wall_time() - self.job[1] > self.config.detector_timeout:
            self._fail("Detector exceeded detector_timeout")
            self.worker.stop()
            return
        if not self.worker.alive():
            self._fail("Detector process exited unexpectedly")
            return
        if not self.worker.ready():
            if self.wall_time() - self.worker_started > self.config.detector_startup_timeout:
                self._fail("Detector initialization exceeded detector_startup_timeout")
                self.worker.stop()
            return
        if self.worker_ready_at is None:
            self.worker_ready_at = self.wall_time()
            self.node.get_logger().info(
                f"Mine detector initialized in {self.worker_ready_at - self.worker_started:.2f} s"
            )
        self.mine_map.update(self.config.fusion_batch_size, self.config.fusion_time_budget)
        if self.job is not None or self.mine_map.pending or self.latest_frame is None:
            return
        image, stamp, k, received = self.latest_frame
        pose = self.history.sample(stamp)
        if pose is None:
            self.sync_reason = "Waiting for position/attitude bracketing the image timestamp"
            if self.wall_time() - received > self.config.camera_timeout:
                self.latest_frame = None
                self.frames_dropped += 1
            return
        position, attitude = pose
        context = FrameContext(
            stamp, tuple(position), tuple(attitude), k, image.width, image.height
        )
        if self.worker.submit(image, context):
            self.latest_frame = None
            self.last_submitted_stamp = stamp
            # Queue/worker delays must not make an old image appear freshly received.
            self.usable_received = received
            self.job = (context, self.wall_time())

    def stop(self) -> None:
        """Release subscriptions and kill pending detector work without draining a backlog."""
        if not self.running:
            return
        self.running = False
        for subscription in self.subscriptions:
            self.node.destroy_subscription(subscription)
        self.worker.stop()
        self.latest_frame = self.job = None
        self.mine_map.discard_pending()

    def metadata(self) -> dict:
        """Describe detector availability and processing losses in the exported map."""
        return {
            "detector": self.detector_factory.name,
            "detection_available": self.detector_factory.available,
            "frames_received": self.frames_received,
            "frames_processed": self.frames_processed,
            "frames_dropped": self.frames_dropped,
            "detection_errors": self.detection_errors,
            "truncated_frames": self.truncated_frames,
        }
