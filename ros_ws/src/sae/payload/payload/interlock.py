"""Ground-only motion authorization and one-way handoff between isolated rovers."""

import math

import numpy as np

from payload.delivery import Aircraft, vector
from payload.dlz import Landing


class GroundCheck:
    """Validate the read-only PX4 outputs on each receipt and every control tick."""

    # LandDetector publishes on changes and at 1 Hz, Commander at 2 Hz.
    MAX_AGE = {"land": 1.6, "status": 0.9, "attitude": 0.5, "gps": 0.5}

    def __init__(self):
        self.inputs = {}
        self.reference = None
        self.failure = None

    @staticmethod
    def validate(key, msg):
        if msg.timestamp <= 0:
            raise ValueError("Invalid PX4 timestamp")
        if key == "status" and (
            msg.arming_state != msg.ARMING_STATE_DISARMED
            or msg.failsafe
            or msg.calibration_enabled
            or msg.failure_detector_status
        ):
            raise ValueError("Aircraft armed or unhealthy")
        if key == "land" and (not msg.landed or not msg.at_rest or msg.freefall):
            raise ValueError("Aircraft must be landed and at rest")
        if key == "gps":
            if msg.fix_type != 6:
                raise ValueError("Aircraft needs RTK fixed")
            if msg.jamming_state >= 3 or msg.spoofing_state >= 3 or not 0 < msg.eph <= 0.035:
                raise ValueError("Unreliable aircraft GPS or horizontal uncertainty over 35 mm")

    def receive(self, key, msg, now):
        if key not in self.MAX_AGE:
            return
        old = self.inputs.get(key)
        try:
            self.validate(key, msg)
            if old:
                age, previous = now - old[0], old[1]
                if msg.timestamp < previous.timestamp or age < 0 or age > self.MAX_AGE[key]:
                    raise ValueError(f"Reset or interrupted PX4 {key}")
                if key == "attitude" and msg.quat_reset_counter != previous.quat_reset_counter:
                    raise ValueError("Aircraft attitude estimator reset")
                if key == "status" and msg.system_id != previous.system_id:
                    raise ValueError("Aircraft identity changed")
                if msg.timestamp == previous.timestamp:
                    return
        except ValueError as exc:
            if self.reference is not None:
                self.failure = str(exc)
            if old and msg.timestamp < old[1].timestamp:
                self.inputs.clear()
        self.inputs[key] = now, msg

    def check(self, now):
        if self.failure:
            raise ValueError(self.failure)
        for key, limit in self.MAX_AGE.items():
            if key not in self.inputs or not 0 <= now - self.inputs[key][0] <= limit:
                raise ValueError(f"Missing fresh PX4 {key}")
            self.validate(key, self.inputs[key][1])
        attitude = self.inputs["attitude"][1]
        for key, limit in self.MAX_AGE.items():
            if abs(self.inputs[key][1].timestamp - attitude.timestamp) > limit * 1e6:
                raise ValueError(f"Unsynchronized PX4 {key}")
        if self.reference is None:
            self.reference = attitude.timestamp

    def clear(self):
        self.reference = self.failure = None


def recorded_aircraft(record, survey):
    """Check the observation and calibration that produced a stored WGS84 fix."""
    try:
        plane = Aircraft(**record["aircraft"])
        lever = vector(record["antenna_to_tag21_frd_m"], 3)
        mount = np.asarray(record["map_to_frd"], dtype=float)
        if (
            mount.shape != (3, 3)
            or not np.isfinite(mount).all()
            or not np.allclose(mount.T @ mount, np.eye(3), atol=1e-5)
            or np.linalg.det(mount) < 0
        ):
            raise ValueError("Invalid rotation in saved fix")
        position = plane.coordinates(lever + mount @ vector(record["tag21_to_base_map_m"], 3))
        if math.dist(survey.capture_position(position), survey.capture_position(record)) > 0.002:
            raise ValueError("Parking fix does not match recorded observations")
        return plane
    except (KeyError, TypeError, OverflowError) as exc:
        raise ValueError("Incomplete aircraft observations in parking record") from exc


def confirm_peer(record, pilot, aircraft, *, after_us=None):
    """Bind a delivered rover's fix to the current stationary landing."""
    try:
        old = recorded_aircraft(record, pilot.landing.survey)
        observed = Landing(pilot.landing.survey, old, pilot.delivery)
        dt = aircraft.attitude_us - old.attitude_us
        if after_us is not None and (old.attitude_us < after_us or not -250_000 <= dt <= 2_000_000):
            raise ValueError("Handoff outside this exchange")
        if (
            np.linalg.norm(observed.center - pilot.landing.center) >= 0.035
            or np.linalg.norm(observed.rotation[:, 0] - pilot.landing.rotation[:, 0]) >= 0.04
        ):
            raise ValueError("Peer parked on another landing")
        if not np.allclose(vector(record["antenna_to_tag21_frd_m"], 3), pilot.delivery.lever):
            raise ValueError("Aircraft antenna calibration differs")
        if not np.allclose(record["map_to_frd"], pilot.delivery.map_to_frd):
            raise ValueError("Aircraft frame calibration differs")
    except (KeyError, TypeError, OverflowError) as exc:
        raise ValueError("Invalid peer handoff") from exc


def check_message(message, exchange_id, waiting_id, peer_id):
    if (
        not isinstance(message, dict)
        or not exchange_id
        or message.get("exchange_id") != exchange_id
    ):
        raise ValueError("Different exchange")
    record = message.get("parked")
    if (
        not isinstance(record, dict)
        or type(message.get("waiting_id")) is not int
        or message.get("waiting_id") != waiting_id
        or type(record.get("payload_id")) is not int
        or record.get("payload_id") != peer_id
        or peer_id == waiting_id
    ):
        raise ValueError("Unexpected exchange participant")
    return record
