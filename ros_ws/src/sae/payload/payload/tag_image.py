"""AprilTag pixels in the full calibrated image, shared by the Pi and the simulator."""

import math
from types import SimpleNamespace

import cv2
import numpy as np


def image_view(message):
    """View an 8-bit sensor_msgs/Image without copying or decoding row padding."""
    channels = {"mono8": 1, "rgb8": 3, "bgr8": 3}.get(message.encoding)
    h, w, stride = message.height, message.width, message.step
    if not channels or min(h, w) <= 0 or stride < channels * w or len(message.data) != h * stride:
        raise ValueError("Expected a complete mono8, rgb8 or bgr8 camera frame")
    rows = np.frombuffer(message.data, np.uint8).reshape(h, stride)[:, : w * channels]
    return rows if channels == 1 else rows.reshape(h, w, channels)


def band(height, k, pitch_rad=0.0, roll_rad=0.0):
    """Keep near-spar corners in view on the level, forward-facing camera."""
    if (
        len(k) != 9
        or not all(map(math.isfinite, k))
        or min(k[0], k[4]) <= 0
        or k[8] != 1
        or not 0 < k[5] < height
    ):
        raise ValueError("Invalid pinhole camera calibration")
    if not all(abs(v) <= math.pi / 4 for v in (pitch_rad, roll_rad)):
        raise ValueError("Check forward-camera pitch and roll in radians")
    half_band = max(height // 6, math.ceil(0.29 * k[4] + k[2] * abs(math.tan(roll_rad))))
    center = round(k[5] + k[4] * math.tan(pitch_rad))
    if not 0 < center < height:
        raise ValueError("Calibrated lens misses the horizon")
    return max(0, center - half_band), min(height, center + half_band)


def detect(detector, image, k=None, *, bgr=False, pitch_rad=0.0, roll_rad=0.0):
    """Accept luminance directly or convert the selected strip once."""
    start, end = (
        band(image.shape[0], k, pitch_rad, roll_rad) if k is not None else (0, image.shape[0])
    )
    roi = image[start:end]
    gray = (
        np.ascontiguousarray(roi)
        if roi.ndim == 2
        else cv2.cvtColor(roi, cv2.COLOR_BGR2GRAY if bgr else cv2.COLOR_RGB2GRAY)
    )
    for tag in detector.detect(gray):
        yield SimpleNamespace(
            id=int(tag.tag_id),
            family=tag.tag_family.decode(),
            hamming=int(tag.hamming),
            decision_margin=float(tag.decision_margin),
            corners=[SimpleNamespace(x=float(x), y=float(y) + start) for x, y in tag.corners],
            center=(float(tag.center[0]), float(tag.center[1]) + start),
            homography=(np.array([[1, 0, 0], [0, 1, start], [0, 0, 1]]) @ tag.homography).ravel(),
        )
