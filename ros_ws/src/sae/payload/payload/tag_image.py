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


def _retry_small_tag(detector, gray, tag):
    """Try one local resampling. A corrected bit alone is never a usable pose."""
    x, y = (int(round(v)) for v in tag.center)
    left, top = max(0, x - 36), max(0, y - 36)
    patch = gray[top : y + 36, left : x + 36]
    if not patch.size:
        return None
    zoom = cv2.resize(patch, None, fx=2, fy=2, interpolation=cv2.INTER_LANCZOS4)
    for other in detector.detect(zoom):
        if (
            other.tag_family == tag.tag_family
            and other.tag_id == tag.tag_id
            and other.hamming == 0
            and other.decision_margin >= 30
            and np.max(np.linalg.norm(other.corners * 0.5 + [left, top] - tag.corners, axis=1))
            <= 1.5
        ):
            return other, left, top
    return None


def _gray(roi, bgr):
    if roi.ndim == 2:
        return np.ascontiguousarray(roi)
    return cv2.cvtColor(roi, cv2.COLOR_BGR2GRAY if bgr else cv2.COLOR_RGB2GRAY)


def _large_fin(tag, start, end):
    # At the fin the print can extend above or below the strip. Restrict
    # the second pass to large, clean fin tags clipped by the first crop.
    if (
        tag.tag_family != b"tag36h11"
        or tag.tag_id not in (26, 27)
        or tag.hamming != 0
        or not tag.decision_margin >= 30
    ):
        return False
    vertices = np.asarray(tag.corners)
    spans = np.linalg.norm(vertices - np.roll(vertices, 1, axis=0), axis=1)
    return bool(
        np.isfinite(vertices).all()
        and min(spans) >= 32
        and (2 * min(vertices[:, 1]) < start + 3 or 2 * max(vertices[:, 1]) > end - 3)
    )


def _full_frame(tag, sx, sy, left, top):
    """Undo any crop and scaling in the calibrated pixel coordinates."""
    transform = np.array([[sx, 0, left], [0, sy, top], [0, 0, 1]])
    return SimpleNamespace(
        id=int(tag.tag_id),
        family=tag.tag_family.decode(),
        hamming=int(tag.hamming),
        decision_margin=float(tag.decision_margin),
        corners=[
            SimpleNamespace(x=float(x) * sx + left, y=float(y) * sy + top) for x, y in tag.corners
        ],
        center=(float(tag.center[0]) * sx + left, float(tag.center[1]) * sy + top),
        homography=(transform @ tag.homography).ravel(),
    )


def _spar_beside_fin(detector, gray, fin, start):
    """The near fin can cover the wing print and leave the spar almost edge-on."""
    if (
        fin.tag_family != b"tag36h11"
        or fin.tag_id not in (26, 27)
        or fin.hamming != 0
        or not fin.decision_margin >= 30
        or not np.isfinite(fin.center).all()
    ):
        return None
    vertices = np.asarray(fin.corners)
    spans = np.linalg.norm(vertices - np.roll(vertices, 1, axis=0), axis=1)
    if not (min(spans) >= 18 and max(spans) <= 70):
        return None
    # Only the dock-side strip inward of the fin, at most 200 by 144 px.
    # Undo horizontal foreshortening locally. The detector must read a
    # different ID from these pixels with no corrected bits. No synthetic
    # corners or pose predictions go into the fit.
    x, y = (int(round(v)) for v in fin.center)
    left, right = (x + 12, x + 212) if fin.tag_id == 26 else (x - 212, x - 12)
    left, top = max(0, left), max(0, y - 84)
    if right <= left:
        return None
    patch = gray[top : y + 60, left:right]
    if min(patch.shape) < 24:
        return None
    zoom = cv2.resize(patch, None, fx=2, fy=1, interpolation=cv2.INTER_LANCZOS4)
    candidates = [
        t for t in detector.detect(zoom) if t.tag_family == fin.tag_family and t.tag_id == 21
    ]
    if len(candidates) != 1:
        return None
    tag = candidates[0]
    if tag.hamming != 0 or not tag.decision_margin >= 30:
        return None
    p = np.asarray(tag.corners) * [0.5, 1]
    if not np.isfinite(p).all() or min(np.linalg.norm(p - np.roll(p, 1, axis=0), axis=1)) < 10:
        return None
    return _full_frame(tag, 0.5, 1, left, top + start)


def detect(detector, image, k=None, *, bgr=False, pitch_rad=0.0, roll_rad=0.0):
    """Accept luminance directly or convert the selected strip once."""
    start, end = (
        band(image.shape[0], k, pitch_rad, roll_rad) if k is not None else (0, image.shape[0])
    )
    gray = _gray(image[start:end], bgr)
    tags = list(detector.detect(gray))
    step = 1
    if not tags and (start or end < image.shape[0]):
        # A second view of the same exposure is still only one observation.
        # Decimate before colour conversion to bound the cost of a missed frame.
        reduced = _gray(image[::2, ::2], bgr)
        tags = [tag for tag in detector.detect(reduced) if _large_fin(tag, start, end)]
        start, step = 0, 2
    # Distant 50.8 mm prints can land between pixels as the rover turns.
    # Re-read only a small patch of an already localized aircraft candidate.
    # Cap the extra work and never merge two reads into two observations.
    retries = 0
    for tag in tags:
        scale, left, top = float(step), 0, start
        if (
            step == 1
            and retries < 3
            and tag.tag_family == b"tag36h11"
            and 20 <= tag.tag_id <= 27
            and 0 < tag.hamming <= 2
            and tag.decision_margin >= 30
            and np.isfinite(tag.center).all()
            and np.max(np.abs(tag.corners - tag.center)) <= 26
        ):
            retries += 1
            retry = _retry_small_tag(detector, gray, tag)
            if retry is not None:
                tag, left, patch_top = retry
                top += patch_top
                scale = 0.5
        yield _full_frame(tag, scale, scale, left, top)
    if step == 1 and len(tags) == 1:
        spar = _spar_beside_fin(detector, gray, tags[0], start)
        if spar is not None:
            yield spar
