"""PLACEHOLDER perception: image + nearby pose -> colour detector -> mine map.

Detection runs synchronously once per update. Keep the detector lightweight;
replace this simple pipeline when a heavier model or precise pose matching is needed.
"""

import time
from collections import deque
from dataclasses import dataclass

import numpy as np
from px4_msgs.msg import TimesyncStatus, VehicleAttitude, VehicleLocalPosition
from pydantic import BaseModel, ConfigDict, PositiveFloat
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image

from iarc_flight.detection import SimMineDetector
from iarc_flight.minemap import FrameContext
from iarc_flight.runtime.gps import PX4_QOS


class PerceptionConfig(BaseModel):
    model_config = ConfigDict(extra="forbid", allow_inf_nan=False)
    image_topic: str = "camera"
    camera_info_topic: str = "camera_info"
    camera_timeout: PositiveFloat = 10.0
    pose_timeout: PositiveFloat = 2.0
    pose_max_gap: PositiveFloat = 0.2
    use_sim_clock: bool = True
    px4_dds_time_sync: bool = False


@dataclass(frozen=True)
class PerceptionStatus:
    state: str
    reason: str


class PlaceholderDetector:
    name = "placeholder"
    available = False

    def detect(self, image, context):
        return []


class Perception:
    def __init__(self, node, vehicle, config, mine_map, detector=None):
        self.node, self.vehicle, self.config, self.mine_map = node, vehicle, config, mine_map
        self.detector = detector if detector is not None else SimMineDetector()
        self.detector_factory = type(self.detector)
        self.running = False

    def start(self):
        self.positions, self.attitudes = deque(maxlen=200), deque(maxlen=200)
        self.info = self.image = self.error = self.offset_us = None
        self.frame_reset = None
        self.last_frame = None
        self.frames_received = self.frames_processed = self.frames_dropped = 0
        self.running = True
        self.subscriptions = []
        for message, topic, callback, qos in (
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
            self.subscriptions.append(self.node.create_subscription(message, topic, callback, qos))
        if self.config.use_sim_clock and self.config.px4_dds_time_sync:
            self.subscriptions.append(
                self.node.create_subscription(
                    TimesyncStatus,
                    self.vehicle.px4_transport_path("out/timesync_status"),
                    self._on_timesync,
                    PX4_QOS,
                )
            )

    def _on_timesync(self, message):
        if message.source_protocol == TimesyncStatus.SOURCE_PROTOCOL_DDS:
            self.offset_us = message.estimated_offset

    def _stamp(self, message):
        if self.config.use_sim_clock and self.config.px4_dds_time_sync:
            if self.offset_us is None:
                return None
            return (message.timestamp_sample + self.offset_us) * 1e-6
        return message.timestamp_sample * 1e-6

    def _on_position(self, message):
        if not message.xy_valid or not message.z_valid:
            return
        reset = (message.xy_reset_counter, message.z_reset_counter)
        if self.frame_reset is not None and reset != self.frame_reset:
            self.error = "PX4 local position frame reset"
        self.frame_reset = reset
        stamp = self._stamp(message)
        position = (message.x, message.y, message.z)
        if stamp is not None and np.all(np.isfinite(position)):
            self.positions.append((stamp, position, time.monotonic()))

    def _on_attitude(self, message):
        stamp = self._stamp(message)
        if stamp is not None and np.all(np.isfinite(message.q)) and np.linalg.norm(message.q) > 0:
            self.attitudes.append((stamp, tuple(message.q), time.monotonic()))

    def _on_info(self, message):
        # The simple projection requires rectified pinhole images.
        k = np.asarray(message.k).reshape(3, 3)
        if np.all(np.isfinite(k)) and k[0, 0] > 0 and k[1, 1] > 0 and not any(message.d):
            self.info = message
        else:
            self.info = None

    def _on_image(self, image):
        self.frames_received += 1
        if self.image is not None:
            self.frames_dropped += 1
        self.image = (image, time.monotonic())

    @property
    def status(self):
        if not self.running:
            return PerceptionStatus("stopped", "Perception stopped")
        if self.error:
            return PerceptionStatus("failed", self.error)
        if self.last_frame is None:
            return PerceptionStatus("waiting", "Waiting for calibrated image and matching pose")
        now = time.monotonic()
        if now - self.last_frame > self.config.camera_timeout:
            return PerceptionStatus("stale", "Camera frames are stale")
        if any(
            not samples or now - samples[-1][2] > self.config.pose_timeout
            for samples in (self.positions, self.attitudes)
        ):
            return PerceptionStatus("stale", "Position or attitude stream is stale")
        return PerceptionStatus("ready", "Camera detection and mapping active")

    def update(self):
        if not self.running or self.error or self.image is None or self.info is None:
            return
        image, received = self.image
        stamp = image.header.stamp.sec + image.header.stamp.nanosec * 1e-9
        if (image.width, image.height) != (self.info.width, self.info.height):
            self.image = None
            self.frames_dropped += 1
            return
        # TODO: interpolate exposure-time poses; nearest samples are a prototype approximation.
        pose = []
        for samples in (self.positions, self.attitudes):
            if not samples:
                return
            nearest = min(samples, key=lambda sample: abs(sample[0] - stamp))
            if abs(nearest[0] - stamp) > self.config.pose_max_gap:
                if time.monotonic() - received > self.config.camera_timeout:
                    self.image = None
                    self.frames_dropped += 1
                return
            pose.append(nearest[1])
        self.image = None
        context = FrameContext(stamp, *pose, tuple(self.info.k), image.width, image.height)
        try:
            # TODO: plug in a real mine detector; the default only recognizes simulation colours.
            detections = self.detector.detect(image, context)
            self.mine_map.add_frame(context, detections)
            self.frames_processed += 1
            self.last_frame = received
        except Exception as exc:
            self.error = f"Detection/mapping failed: {exc}"

    def stop(self):
        if not self.running:
            return
        self.running = False
        for subscription in self.subscriptions:
            self.node.destroy_subscription(subscription)
        self.image = None

    def metadata(self):
        return dict(
            detector=self.detector_factory.name,
            detection_available=self.detector_factory.available,
            frames_received=self.frames_received,
            frames_processed=self.frames_processed,
            frames_dropped=self.frames_dropped,
        )
