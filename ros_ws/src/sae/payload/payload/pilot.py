"""Portable rover controller. Only the companion handles geodesy, files and camera poses."""

import math
from ctypes import (
    POINTER,
    c_bool,
    c_char_p,
    c_double,
    c_float,
    c_int,
    c_int64,
    c_size_t,
    c_uint32,
    c_void_p,
)
from dataclasses import dataclass

import numpy as np

from payload.delivery import BACK, FINS, FRONT, vector, write_record
from payload.dlz import EDGE_RESERVE, SPAR_OFFSET, Landing, Survey
from payload.interlock import recorded_aircraft
from payload.tracked import TrackedDelivery

PHASES = (
    "hold",
    "reverse",
    "drive",
    "settle",
    "ready",
    "acquire",
    "transit",
    "align",
    "dock",
    "verify",
)
Floats = POINTER(c_float)


def floats(values, n):
    if values is None:
        return None
    return (c_float * n)(*vector(values, n))


@dataclass(frozen=True)
class Calibration:
    # Same defaults as the Gazebo rover. Real deployments must measure these.
    geometry: tuple = (0.01611839, 0.12132, 0.0425, 617)
    # Zero disables only the geometric range estimate. The drive still needs live fixes.
    vision_range_m: float = 0.0
    dock_tolerance: tuple = (0.02, 0.02, 0.10)
    capture_range_m: float = 0.0
    standard_lens: bool = False
    fallback_gap_m: float = EDGE_RESERVE
    # Keep experimental close-release allowances out of uncalibrated field runs.
    compact_delivery: bool = False


def parked_pose(record, landing, *, simulation):
    """Require a matching survey and independently consistent saved coordinates."""
    try:
        if record.get("simulation_only", False) is not simulation:
            raise ValueError("Cannot mix simulated and real handoffs")
        if record["source"] != "aircraft_rtk_and_delivery_tags":
            raise ValueError("Unsupported position source")
        if type(record["payload_id"]) is not int or record["payload_id"] < 0:
            raise ValueError("Invalid rover ID")
        ids = record["tag_ids"]
        rear = record.get("parking_face", "front") == "rear"
        face = BACK if rear else FRONT
        if (
            not isinstance(ids, list)
            or any(type(i) is not int for i in ids)
            or len(set(ids)) != len(ids)
            or len(ids) < 2
            or record.get("parking_face", "front") not in ("front", "rear")
            or not set(ids) <= (face | FINS)
            or face.isdisjoint(ids)
            or FINS.issubset(ids)
        ):
            raise ValueError("Missing dock-side evidence")
        if rear and (
            "aircraft" not in record
            or vector(record["tag21_to_base_map_m"], 3)[0] + SPAR_OFFSET[0] <= 0
        ):
            raise ValueError("Rear evidence requires an aircraft-relative fix behind the wing")
        original = Survey(record["dlz_corners_deg"])
        # A synthetic start fixture can supply just the surveyed pose. A saved
        # field record must reproduce its own coordinates from the sensor data.
        if not simulation or "aircraft" in record:
            recorded_aircraft(record, original)
        survey = landing.survey
        # Winding and first corner can change. Check physical corners, not their indices.
        for corner in original.wgs84:
            if min(np.linalg.norm(survey.corners - survey.enu(*corner), axis=1)) > 0.02:
                raise ValueError("Handoff uses a different survey")
        if (
            np.linalg.norm(original.capture_position(record) - vector(record["parked_enu_m"], 2))
            > 0.02
        ):
            raise ValueError("Inconsistent parked coordinates")
        enu = survey.capture_position(record)
        # capture_position checked the entire footprint against the real
        # survey. A saved stop in the preferred edge band remains valid.
        heading = float(record["parked_heading_enu_rad"])
        if not abs(heading) <= math.pi:
            raise ValueError("Invalid parked heading")
    except (AttributeError, KeyError, TypeError, OverflowError) as exc:
        raise ValueError("Missing or invalid parking record") from exc
    yaw = math.atan2(landing.rotation[1, 0], landing.rotation[0, 0])
    return np.array([*landing.local(enu), math.remainder(heading - yaw, math.tau)])


class Parking:
    """One maneuver per instance, with independent storage in the embedded C++ pilot."""

    def __init__(
        self,
        lib,
        survey,
        delivery,
        aircraft,
        release,
        *,
        peer=None,
        parked=None,
        simulation=False,
        calibration=Calibration(),
    ):
        self.delivery = delivery
        self.landing = Landing(survey, aircraft, delivery)
        self.returning = parked is not None
        self.simulation = simulation
        self.calibration = calibration
        self.tracker = (
            TrackedDelivery() if calibration.standard_lens and not self.returning else None
        )
        self.dock = vector(release, 3)
        start = None
        obstacle = waiting = None
        if self.returning:
            start = parked_pose(parked, self.landing, simulation=simulation)
            if parked["payload_id"] != delivery.payload_id:
                raise ValueError("Parking record belongs to another rover")
        if peer is not None:
            waiting = parked_pose(peer, self.landing, simulation=simulation)
            obstacle = waiting[:2]
            if peer["payload_id"] == delivery.payload_id:
                raise ValueError("Exchange requires two different rovers")
        self.peer = obstacle
        self.xy = (start if self.returning else self.dock)[:2].copy()
        self.yaw = (start if self.returning else self.dock)[2]
        corners = np.array([self.landing.local(p) for p in survey.corners])
        if not hasattr(lib, "pilot_abi") or lib.pilot_abi() != 7:
            raise ValueError("Rebuild the pilot library for the current bridge")
        lib.pilot_bytes.argtypes = []
        lib.pilot_bytes.restype = c_size_t
        self.storage = (c_double * ((lib.pilot_bytes() + 7) // 8))()
        plan = lib.plan_maneuver
        plan.argtypes = [c_void_p, *([Floats] * 8), c_int]
        plan.restype = c_char_p
        target = (c_float * 9)()
        route = (c_float * 28)()

        if not EDGE_RESERVE <= calibration.fallback_gap_m <= 0.80:
            raise ValueError("Parking fallback must be between 0.12 and 0.80 m")
        problem = plan(
            self.storage,
            floats(corners.ravel(), 8),
            floats(self.dock, 3),
            floats(start, 3),
            floats(obstacle, 2),
            floats(calibration.geometry, 4),
            floats(
                [
                    calibration.vision_range_m,
                    *calibration.dock_tolerance,
                    calibration.capture_range_m,
                    calibration.fallback_gap_m,
                    float(calibration.standard_lens),
                    float(simulation or calibration.compact_delivery),
                ],
                8,
            ),
            target,
            route,
            14,
        )
        if problem:
            raise ValueError(problem.decode())
        self.target = np.array(target[:2])
        self.route = np.array(route[: 2 * int(target[2])]).reshape(-1, 2)
        self.park_gap_m = round(target[3], 6)
        self.reverse_switch = target[4]
        self.reverse_speed = target[5]
        self.edge_floor = target[6]
        self.delivery_only = bool(target[7])
        self.transit_delivery = bool(int(target[8]) & 1)
        self.close_pass = bool(int(target[8]) & 2)
        self.peer_floor = 0.27
        if self.close_pass:
            self.peer_floor = 0.206
        elif (
            self.transit_delivery
            and self.peer is not None
            and (simulation or calibration.compact_delivery)
        ):
            # If A was lowered inside the usual buffer, the only allowed
            # exception is to open the gap immediately. Never re-enter it.
            self.peer_floor = min(0.27, max(0.206, math.dist(self.xy, self.peer) - 0.005))
        self.guidance = lib.delivery_guidance
        self.guidance.argtypes = [c_void_p, *([c_float] * 5), c_bool, c_bool, Floats]
        self.guidance.restype = c_bool
        self.command = (c_float * 2)()
        self.navigate = lib.navigate
        self.navigate.argtypes = [
            c_void_p,
            c_int64,
            c_int64,
            c_int64,
            c_float,
            c_bool,
            c_int64,
            Floats,
            c_uint32,
            Floats,
        ]
        self.navigate.restype = c_char_p
        self.ready = False
        self.telemetry = None
        self.last_image = 0
        self.phase = "acquire" if self.returning else "reverse"
        self.reason = ""
        self.fix = None

    @property
    def front_track(self):
        """Use close-range front fits until a planned detour reaches the end of a wing."""
        return bool(self.tracker) and (
            not self.transit_delivery or self.phase == "reverse" or self.xy[0] < -0.24
        )

    def check_aircraft(self, now, aircraft):
        landing = Landing(self.landing.survey, aircraft, self.delivery)
        stamps = aircraft.gps_us, aircraft.attitude_us
        if self.telemetry is None:
            self.telemetry = [(s, now) for s in stamps]
        for i, s in enumerate(stamps):
            old, received = self.telemetry[i]
            if s < old or (s == old and now - received > 0.5):
                raise ValueError("Stale aircraft data")
            if s > old:
                self.telemetry[i] = s, now
        if (
            np.linalg.norm(landing.center - self.landing.center) >= 0.035
            or np.linalg.norm(landing.rotation[:, 0] - self.landing.rotation[:, 0]) >= 0.04
        ):
            raise ValueError("Aircraft moved since preparation")

    def step(self, now, ticks, gyro, aircraft, vision, camera_age_s=0):
        if self.phase in ("hold", "ready"):
            return (0.0, 0.0)
        sample = (c_float * 3)()
        stamp = mask = 0
        self.fix = None
        self.rejection = ""
        if self.tracker:
            try:
                return self.tracker.step(self, now, ticks, gyro, aircraft, vision, camera_age_s)
            except (ValueError, OverflowError) as exc:
                self.phase = "hold"
                self.reason = str(exc)
                return (0.0, 0.0)
        if vision and 0 <= camera_age_s <= 0.15:
            image, base, yaw, ids = vision
            unique = set(ids)
            valid = len(unique) == len(ids) and bool(ids) and unique.issubset(range(20, 28))
            if not self.returning:
                valid &= (
                    len(unique) >= 2 and not FRONT.isdisjoint(unique) and unique <= (FRONT | FINS)
                )
            if valid and image > self.last_image and np.isfinite(yaw) and abs(yaw) <= math.pi:
                sample[:] = (*(vector(base, 3)[:2] + SPAR_OFFSET), yaw)
                stamp = self.last_image = image
                mask = sum(1 << int(i) for i in unique)
        try:
            self.check_aircraft(now, aircraft)
            valid = True
        except ValueError as exc:
            valid = False
            self.reason = str(exc)
        out = (c_float * 7)()
        now_us = round(now * 1e6)
        camera_us = round((now - camera_age_s) * 1e6) if stamp else 0
        reason = self.navigate(
            self.storage,
            now_us,
            int(ticks[0]),
            int(ticks[1]),
            gyro,
            valid,
            camera_us,
            sample,
            mask,
            out,
        ).decode()
        if valid:
            self.reason = reason
        self.xy = np.array(out[2:4])
        self.yaw = out[4]
        self.phase = PHASES[int(out[5])]
        self.ready = self.phase == "ready"
        if out[6] and stamp and self.phase != "hold":
            if self.returning:
                self.fix = aircraft.coordinates(
                    self.delivery.lever + self.delivery.map_to_frd @ base
                )
            else:
                self.fix = self.delivery.observe(stamp, now, aircraft, base, ids)
        elif vision:
            self.delivery.samples.clear()
            self.rejection = "Rejected stale or inconsistent vision"
        return tuple(out[:2])

    def save(self, now, folder, *, simulation=None, attempt_id=None):
        record = self.record(now, simulation=simulation, attempt_id=attempt_id)
        self.delivery.saved = write_record(folder, record)
        return self.delivery.saved

    def record(self, now, *, simulation=None, attempt_id=None):
        if not self.ready or self.returning:
            raise ValueError("No confirmed delivery stop")
        angle = math.atan2(self.landing.rotation[1, 0], self.landing.rotation[0, 0]) + self.yaw
        record = self.delivery.record(
            now,
            survey=self.landing.survey,
            simulation=self.simulation or bool(simulation),
            heading_enu_rad=angle,
            attempt_id=attempt_id,
        )
        if self.transit_delivery and not BACK.isdisjoint(record["tag_ids"]):
            record["parking_face"] = "rear"
        return record
