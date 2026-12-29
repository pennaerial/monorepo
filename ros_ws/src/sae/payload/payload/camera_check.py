"""Measure delivered camera frames on a stationary rover with no drive or flight bridge."""

import json
import math
from collections import Counter
from time import monotonic

import cv2
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException

from payload.camera_input import CameraInput
from payload.capture import capture_pose
from payload.delivery import SPAR, vector
from payload.dlz import SPAR_OFFSET
from payload.permission import DriveFrames


def percentile(values):
    return round(float(np.percentile(values, 95)), 2) if values else None


class CameraCheck(CameraInput):
    """No motor, mechanism, contact or PX4 interfaces. Reports never grant permission."""

    def __init__(self, *, cli_args=None):
        super().__init__("camera_check", cli_args=cli_args)
        self.view = self.declare_parameter("view", "stream").value
        if self.view not in ("stream", "dock", "park"):
            raise ValueError("Choose stream, dock or park")
        self.duration = self.declare_parameter("duration_s", 20.0).value
        if not 3 <= self.duration <= 120:
            raise ValueError("Choose a duration of 3 to 120 seconds")
        if self.view != "stream":
            self.pose = vector(self.declare_parameter("measured_pose", [math.nan] * 3).value, 3)
            if abs(self.pose[2]) > math.pi:
                raise ValueError("Use a measured heading in radians")
        self.frames = DriveFrames()
        self.received = self.usable = self.views = self.last_stamp = self.scored = 0
        self.latest = None
        self.errors = Counter()
        self.tags = Counter()
        self.age_ms = []
        self.xy_mm = []
        self.yaw_deg = []
        self.eligible = self.polls = 0
        self.start = self.last_usable = monotonic()
        self.gap = 0
        self.create_timer(0.025, self.poll)

    def measure(self, msg, info):
        if self.view == "stream":
            return None
        base, yaw, ids = capture_pose(
            self.camera,
            msg.detections,
            info.k,
            info.d,
            self.pose[:2],
            self.pose[2],
            delivery=self.view == "park",
        )
        if self.view == "dock" and SPAR not in ids:
            raise ValueError("Missing near spar")
        if self.view == "park" and len(ids) < 2:
            raise ValueError("Missing parking pair")
        xy = math.dist(self.pose[:2], base[:2] + SPAR_OFFSET)
        angle = abs(math.remainder(yaw - self.pose[2], math.tau))
        return xy * 1000, math.degrees(angle)

    def on_tags(self, msg):
        try:
            stamp, info = self.camera_frame(msg, monotonic())
            if stamp <= self.last_stamp:
                raise ValueError("Repeated or reversed exposure clock")
        except ValueError as exc:
            self.errors[str(exc)] += 1
            return
        self.last_stamp = stamp
        self.received += 1
        self.tags.update({tag.id for tag in msg.detections})
        try:
            result = self.measure(msg, info)
        except (cv2.error, np.linalg.LinAlgError):
            self.errors["Camera fit failed"] += 1
            result = None
        except ValueError as exc:
            self.errors[str(exc)] += 1
            result = None
        age = (self.get_clock().now().nanoseconds - stamp) / 1e9
        self.age_ms.append(age * 1000)
        if not 0 <= age <= 0.15:
            self.errors["Exposure too old after processing or clock changed"] += 1
        self.latest = stamp, result
        self.frames.observe(stamp, monotonic(), age)

    def poll(self):
        now = monotonic()
        previous = self.frames.tick_s
        self.frames.poll(now)
        if previous == self.frames.tick_s:
            return
        if now - self.start >= 2:
            self.eligible += self.frames.ready(now)
            self.polls += 1
        if not self.frames.usable.frames:
            return
        stamp = self.frames.usable.frames[-1][0]
        if stamp <= self.scored:
            return
        self.scored = stamp
        self.usable += 1
        self.gap = max(self.gap, now - self.last_usable)
        self.last_usable = now
        if self.latest and stamp == self.latest[0] and self.latest[1] is not None:
            self.views += 1
            xy, yaw = self.latest[1]
            self.xy_mm.append(xy)
            self.yaw_deg.append(yaw)

    def report(self):
        now = monotonic()
        seconds = max(now - self.start, 1e-9)
        return dict(
            view=self.view,
            seconds=round(seconds, 2),
            received_hz=round(self.received / seconds, 2),
            usable_hz=round(self.usable / seconds, 2),
            camera_gate_percent_after_2s=round(100 * self.eligible / self.polls, 1)
            if self.polls
            else None,
            longest_gap_ms=round(1000 * max(self.gap, now - self.last_usable), 1),
            age_after_fit_p95_ms=percentile(self.age_ms),
            fitted_hz=None if self.view == "stream" else round(self.views / seconds, 2),
            xy_error_p95_mm=percentile(self.xy_mm),
            heading_error_p95_deg=percentile(self.yaw_deg),
            frames_by_id=dict(self.tags),
            rejected=dict(self.errors),
        )


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = CameraCheck()
        while rclpy.ok() and monotonic() - node.start < node.duration:
            rclpy.spin_once(node, timeout_sec=0.1)
        print(json.dumps(node.report(), indent=2, allow_nan=False))
        if not node.usable or (node.view != "stream" and not node.views):
            return 2
        return 0
    except (KeyboardInterrupt, ExternalShutdownException):
        return 130
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
