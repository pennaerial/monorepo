"""Estimate a parked rover's WGS84 coordinates from the landed aircraft."""

import json
import math
import os
from collections import deque
from dataclasses import asdict, dataclass
from datetime import datetime, timezone
from pathlib import Path
from tempfile import NamedTemporaryFile
from uuid import uuid4

import cv2
import numpy as np

from payload.tag_map import CAMERA_LINK_FROM_OPTICAL, quaternion_to_matrix

SPAR = 21
FRONT = {20, SPAR, 22}
BACK = {23, 24, 25}
FINS = {26, 27}
MAX_AGE_S = 0.5


def vector(values, size):
    a = np.asarray(values, dtype=float)
    if a.shape != (size,) or not np.isfinite(a).all():
        raise ValueError(f"Expected {size} finite calibration values")
    return a


def rotation(xyzw):
    q = vector(xyzw, 4)
    if abs(np.linalg.norm(q) - 1) > 0.01:
        raise ValueError("Expected a unit quaternion")
    return quaternion_to_matrix(*q)


class FrontCamera:
    """Fit dock-side and visible fin tags together in a frame centered on tag 21."""

    def __init__(
        self,
        tag_map,
        camera_offset_m,
        base_height_m=0.02237,
        yaw_rad=0.0,
        pitch_rad=0.0,
        roll_rad=0.0,
    ):
        self.family, size, tags = tag_map
        if not math.isfinite(yaw_rad) or abs(yaw_rad) > math.pi:
            raise ValueError("Expected camera yaw in radians between -pi and pi")
        self.yaw_rad = yaw_rad
        if not all(abs(v) <= math.pi / 4 for v in (pitch_rad, roll_rad)):
            raise ValueError("Check forward-camera pitch and roll in radians")
        self.pitch_rad = pitch_rad
        self.roll_rad = roll_rad
        # Positive pitch looks up and positive roll turns image right toward the ground.
        cp, sp = math.cos(pitch_rad), math.sin(pitch_rad)
        cr, sr = math.cos(roll_rad), math.sin(roll_rad)
        self.level_from_optical = np.array(
            [[cr, -sr, 0], [cp * sr, cp * cr, -sp], [sp * sr, sp * cr, cp]]
        )
        c, s = math.cos(yaw_rad), math.sin(yaw_rad)
        # Express the measured rover-to-lens lever in the level lens frame.
        self.offset = np.array([[c, s, 0], [-s, c, 0], [0, 0, 1]]) @ vector(camera_offset_m, 3)
        if not math.isfinite(base_height_m) or base_height_m <= 0:
            raise ValueError("Invalid rover base height")
        # The aircraft map has ground at Z=0. Reject the wrong planar pose solution.
        self.expected_z = base_height_m - tags[SPAR].position[2]
        # Subtract the spar center so Gazebo's fixed spawn offset cannot enter the RTK fix.
        # Native libapriltag p[0..3], starting at bottom left in the printed tag frame.
        square = size / 2 * np.array([[-1, 1, 0], [1, 1, 0], [1, -1, 0], [-1, -1, 0]])
        self.all_points = {
            i: tags[i].position - tags[SPAR].position + square @ tags[i].rotation.T
            for i in FRONT | BACK | FINS
        }
        self.points = {i: self.all_points[i] for i in FRONT | FINS}
        self.normals = {i: tags[i].rotation[:, 2] for i in self.all_points}

    def rover_yaw(self, lens_yaw):
        return math.remainder(lens_yaw - self.yaw_rad, math.tau)

    def level_rays(self, undistorted):
        if not (self.pitch_rad or self.roll_rad):
            return undistorted
        rays = np.column_stack((undistorted, np.ones(len(undistorted)))) @ self.level_from_optical.T
        if not (rays[:, 2] > 0.1).all():
            raise ValueError("Marker ray outside forward camera model")
        return rays[:, :2] / rays[:, 2, None]

    def locate(self, detections, intrinsics, distortion):
        base, _, ids = self.pose(detections, intrinsics, distortion)
        return base, ids

    def pose(self, detections, intrinsics, distortion):
        """Return rover position, heading in the landed map and contributing tag IDs."""
        pixels = {}
        for tag in detections:
            if (
                tag.id not in self.points
                or tag.family != self.family
                or tag.hamming != 0
                or not tag.decision_margin >= 30
            ):
                continue
            if tag.id in pixels or len(tag.corners) != 4:
                raise ValueError("Duplicate or malformed aircraft tag")
            pixels[tag.id] = [(p.x, p.y) for p in tag.corners]
        # The outside fin stays visible in an oblique view. Require a dock-side
        # tag as well so a fin by itself cannot identify the face being approached.
        if len(pixels) < 2 or FRONT.isdisjoint(pixels):
            raise ValueError("Need two reliable tags including one on the dock face")
        obj = np.concatenate([self.points[i] for i in pixels])
        img = np.concatenate(list(pixels.values())).astype(float)
        k = vector(intrinsics, 9).reshape(3, 3)
        d = np.asarray(distortion, dtype=float)
        if min(k[0, 0], k[1, 1]) <= 0 or not np.isfinite(img).all() or not np.isfinite(d).all():
            raise ValueError("Invalid camera data")
        ok, r, t = cv2.solvePnP(obj, img, k, d, flags=cv2.SOLVEPNP_SQPNP)
        if not ok:
            raise ValueError("No camera pose")
        r, t = cv2.solvePnPRefineLM(obj, img, k, d, r, t)
        rot = cv2.Rodrigues(r)[0]
        projected = cv2.projectPoints(obj, r, t, k, d)[0].reshape(-1, 2)
        error = np.linalg.norm(projected - img, axis=1).max()
        camera = -rot.T @ t.ravel()
        if (
            not error <= 3
            or not np.all((obj @ rot.T + t.ravel())[:, 2] > 0)
            or not camera[0] < 0
            or not np.linalg.norm(camera) <= 4
        ):
            raise ValueError("Inconsistent front-tag geometry")
        map_from_level = rot.T @ self.level_from_optical.T
        base = camera - map_from_level @ CAMERA_LINK_FROM_OPTICAL.T @ self.offset
        if not abs(base[2] - self.expected_z) <= 0.06:
            raise ValueError("Estimated rover height inconsistent with wheels on ground")
        # Remove the surveyed mounting yaw from the projected optical axis.
        forward = map_from_level[:, 2]
        return base, self.rover_yaw(math.atan2(forward[1], forward[0])), sorted(pixels)


@dataclass(frozen=True)
class Aircraft:
    latitude_deg: float
    longitude_deg: float
    fix_type: int
    gps_us: int
    attitude_us: int
    q_wxyz: tuple

    def validate(self):
        if self.fix_type != 6:
            raise ValueError("Aircraft needs RTK fixed")
        if min(self.gps_us, self.attitude_us) <= 0 or abs(self.gps_us - self.attitude_us) > 250_000:
            raise ValueError("Aircraft GPS and attitude timestamps must agree within 250 ms")
        if not (-89.99 < self.latitude_deg < 89.99 and -180 <= self.longitude_deg <= 180):
            raise ValueError("Invalid or near-polar aircraft position")
        w, x, y, z = self.q_wxyz
        return rotation([x, y, z, w])

    def coordinates(self, offset_frd_m):
        north, east, _ = self.validate() @ vector(offset_frd_m, 3)
        lat_scale, lon_scale = metres_per_degree(self.latitude_deg)
        lon = self.longitude_deg + east / lon_scale
        return dict(
            latitude_deg=self.latitude_deg + north / lat_scale,
            longitude_deg=(lon + 180) % 360 - 180,
            north_m=float(north),
            east_m=float(east),
        )


def metres_per_degree(latitude_deg):
    """WGS84 meridional and longitudinal scales for metre-scale offsets."""
    lat = math.radians(latitude_deg)
    e2 = 6.6943799901413165e-3
    scale = 1 - e2 * math.sin(lat) ** 2
    rn = 6378137 / math.sqrt(scale)
    return np.radians([rn * (1 - e2) / scale, rn * math.cos(lat)])


class Delivery:
    """Keep a short history of visual fixes. Save once on explicit parking confirmation."""

    def __init__(self, payload_id, antenna_to_tag21_frd_m, map_to_frd_xyzw):
        if payload_id < 0:
            raise ValueError("Set payload_id to the rover number")
        self.payload_id = payload_id
        self.lever = vector(antenna_to_tag21_frd_m, 3)
        self.map_to_frd = rotation(map_to_frd_xyzw)
        self.samples = deque(maxlen=120)
        self.saved = None

    def observe(self, stamp_ns, now, aircraft, base_m, ids):
        if stamp_ns <= 0 or (self.samples and stamp_ns <= self.samples[-1][0]):
            raise ValueError("Camera timestamps must advance")
        if self.samples and (
            now - self.samples[-1][1] > MAX_AGE_S
            or stamp_ns - self.samples[-1][0] > MAX_AGE_S * 1e9
        ):
            self.samples.clear()
        base_m = vector(base_m, 3)
        # Both terms must be in flight-controller body axes before rotating into NED.
        # At a vertical landing the nose points up, so yaw alone is insufficient.
        offset = self.lever + self.map_to_frd @ base_m
        position = aircraft.coordinates(offset)
        self.samples.append((stamp_ns, now, position, aircraft, base_m, ids))
        while self.samples and now - self.samples[0][1] > 1:
            self.samples.popleft()
        return position

    def park(self, now, directory, **options):
        self.saved = write_record(directory, self.record(now, **options))
        return self.saved

    def pending_stop(self, now):
        """Report why another stationary fix is needed before a handoff."""
        if not self.samples or now - self.samples[-1][1] > MAX_AGE_S:
            return "No fresh delivery fix"
        stamp, _, position, *_ = self.samples[-1]
        if len(self.samples) < 5 or stamp - self.samples[0][0] < 500_000_000:
            return "Wait for at least five fixes spanning half a second"
        # This consistency check cannot detect a constant calibration error.
        # The mission must still explicitly confirm that the rover has stopped.
        for _, _, fix, _, _, _ in self.samples:
            dn = (fix["latitude_deg"] - position["latitude_deg"]) * 111320
            de = (fix["longitude_deg"] - position["longitude_deg"] + 180) % 360 - 180
            de *= 111320 * math.cos(math.radians(position["latitude_deg"]))
            if math.hypot(dn, de) > 0.04:
                return "Parking fixes still moving or inconsistent"
        return None

    def record(
        self,
        now,
        *,
        survey=None,
        simulation=False,
        heading_enu_rad=None,
        attempt_id=None,
    ):
        if self.saved:
            raise ValueError(f"Already saved {self.saved}")
        pending = self.pending_stop(now)
        if pending:
            raise ValueError(pending)
        stamp, _, position, aircraft, base, ids = self.samples[-1]
        record = dict(
            payload_id=self.payload_id,
            saved_utc=datetime.now(timezone.utc).isoformat(),
            source="aircraft_rtk_and_delivery_tags",
            aircraft=asdict(aircraft),
            camera_stamp_ns=stamp,
            tag_ids=ids,
            tag21_to_base_map_m=base.tolist(),
            antenna_to_tag21_frd_m=self.lever.tolist(),
            map_to_frd=self.map_to_frd.tolist(),
            **position,
        )
        if attempt_id is not None:
            record["attempt_id"] = attempt_id
        if survey is not None:
            record["dlz_corners_deg"] = survey.wgs84.tolist()
            record["parked_enu_m"] = survey.capture_position(position).tolist()
        if heading_enu_rad is not None:
            record["parked_heading_enu_rad"] = math.remainder(float(heading_enu_rad), math.tau)
        if simulation:
            record["simulation_only"] = True
        return record


def write_record(directory, record):
    """Persist a validated snapshot without accessing the live sensor buffer."""
    payload_id = record["payload_id"]
    directory = Path(directory).expanduser()
    directory.mkdir(parents=True, exist_ok=True)
    path = directory / f"payload_{payload_id}_{uuid4().hex}.json"
    data = json.dumps(record, indent=2, allow_nan=False) + "\n"
    f = NamedTemporaryFile(dir=directory, delete=False, mode="w", encoding="utf8")
    temp = Path(f.name)
    try:
        with f:
            f.write(data)
            f.flush()
            os.fsync(f.fileno())
        temp.replace(path)
    finally:
        temp.unlink(missing_ok=True)
    return path
