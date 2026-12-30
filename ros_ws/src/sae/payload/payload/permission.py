"""Read-only inputs to the Pi's one-shot delivery and capture interlocks."""

import math
from collections import deque
from dataclasses import dataclass

import numpy as np

from payload.dlz import HALF_PLANE, ROVER_RADIUS
from payload.imu_rest import AIRCRAFT_DWELL_S, IMU_MAX_GAP_S, ImuRest

MISSION_S = 240.0
ROVER_DWELL_S = 0.4
MIN_CONTROL_INTERVAL_S = 0.09


class FlightWindow:
    """A stationary plane during bench setup or preflight must never start the rover."""

    def __init__(self, system_id, reserve_s):
        if type(system_id) is not int or not 1 <= system_id <= 255:
            raise ValueError("Configure the aircraft system ID")
        if type(reserve_s) not in (int, float) or not 0 <= reserve_s < MISSION_S:
            raise ValueError("Configure the remaining mission time reserve")
        self.system_id = system_id
        self.reserve_s = reserve_s
        self.start = self.status = self.airborne_since = None
        self.previous_air = None
        self.ground_seen = self.flown = self.disarmed = False
        self.fault = ""
        self.last = {}

    def receive(self, key, msg, now):
        if key not in ("status", "land"):
            return
        t = msg.timestamp
        if t <= 0 or t < self.last.get(key, 0):
            if self.start is not None:
                self.fault = "Aircraft clock reset"
            return
        if key == "status" and msg.system_id != self.system_id:
            self.fault = "Unexpected aircraft"
            return
        if self.last.get(key) == t:
            return
        self.last[key] = t
        if key == "status":
            armed = msg.arming_state == msg.ARMING_STATE_ARMED
            self.status = now, t, armed
            if not armed and msg.arming_state != msg.ARMING_STATE_DISARMED:
                self.fault = "Invalid aircraft arm state"
                return
            if msg.arming_state == msg.ARMING_STATE_DISARMED:
                if self.start is None:
                    self.ground_seen = True
                elif not self.flown:
                    self.fault = "Disarmed before verified flight"
                else:
                    self.disarmed = True
            if armed and self.ground_seen and self.start is None:
                self.start = now, t
            if armed and self.disarmed:
                self.fault = "Aircraft rearmed"
            if self.start is not None and (msg.failsafe or msg.failure_detector_status):
                self.fault = "Aircraft fault during attempt"
            return
        if self.start is None or self.flown:
            return
        if (
            not self.status
            or not self.status[2]
            or not 0 <= now - self.status[0] <= 0.9
            or abs(self.status[1] - t) > 900_000
            or t < self.start[1]
            or msg.landed
            or msg.ground_contact
            or msg.at_rest
            or msg.freefall
        ):
            self.airborne_since = None
            return
        if (
            self.airborne_since is None
            or self.previous_air is None
            or not 0 <= now - self.previous_air[0] <= 1.6
            or t - self.previous_air[1] > 1_600_000
        ):
            self.airborne_since = now, t
        self.previous_air = now, t
        if min(now - self.airborne_since[0], (t - self.airborne_since[1]) / 1e6) >= 1.0:
            self.flown = True

    def check(self, now, attitude_us):
        if self.fault:
            raise ValueError(self.fault)
        if not self.flown or not self.disarmed:
            raise ValueError("Waiting for flight, landing and disarm")
        elapsed = max(now - self.start[0], (attitude_us - self.start[1]) / 1e6)
        if not 0 <= elapsed < MISSION_S - self.reserve_s:
            self.fault = "Mission time reserve reached"
            raise ValueError(self.fault)


class CameraStream:
    """Check throughput and image age before committing to a release or approach."""

    def __init__(self):
        self.frames = deque(maxlen=7)

    def observe(self, stamp_ns, arrival_s, age_s):
        if self.frames and stamp_ns <= self.frames[-1][0]:
            return
        if not 0 <= age_s <= 0.15 or stamp_ns <= 0:
            self.frames.clear()
            return
        if self.frames and (
            stamp_ns - self.frames[-1][0] > 300_000_000
            or not 0 <= arrival_s - self.frames[-1][1] <= 0.30
        ):
            self.frames.clear()
        self.frames.append((stamp_ns, arrival_s))

    def ready(self, now):
        if len(self.frames) < self.frames.maxlen:
            return False
        start, end = self.frames[0], self.frames[-1]
        return (
            0 <= now - end[1] <= 0.30
            and 0 < end[0] - start[0] <= 1_230_000_000
            and 0 < end[1] - start[1] <= 1.25
        )


class DriveFrames:
    """Rehearse the control clock before lowering. A timely result can miss its tick."""

    def __init__(self):
        self.incoming = CameraStream()
        self.usable = CameraStream()
        self.latest = self.tick_s = None

    def observe(self, stamp_ns, arrival_s, age_s):
        if self.latest is not None and stamp_ns <= self.latest[0]:
            return
        self.incoming.observe(stamp_ns, arrival_s, age_s)
        if not self.incoming.frames:
            self.latest = None
            self.usable.frames.clear()
            return
        self.latest = stamp_ns, arrival_s, age_s

    def poll(self, now):
        if self.tick_s is not None and 0 <= now - self.tick_s < MIN_CONTROL_INTERVAL_S:
            return
        self.tick_s = now
        if self.latest is None:
            return
        stamp, received, age = self.latest
        age += now - received
        # A late frame earns no credit. A repeated frame never counts twice.
        if 0 <= age <= 0.15:
            self.usable.observe(stamp, now, age)

    def ready(self, now):
        return self.incoming.ready(now) and self.usable.ready(now)

    def timing_failure(self, now):
        """Describe the first failed window without consuming another frame."""
        for label, stream in (("detector", self.incoming), ("drive ticks", self.usable)):
            if stream.ready(now):
                continue
            frames = stream.frames
            if not frames:
                return f"{label} has no timely results"
            first, last = frames[0], frames[-1]
            return (
                f"{label} {len(frames)}/{frames.maxlen} results, "
                f"gap {(now - last[1]) * 1000:.0f} ms, "
                f"image span {(last[0] - first[0]) / 1e6:.0f} ms, "
                f"sample span {(last[1] - first[1]) * 1000:.0f} ms"
            )
        return ""


class RoverRest:
    """Watch the encoders and all measured gyro axes, including before the first command."""

    def __init__(self, geometry):
        self.metres_per_tick = math.tau * geometry[0] / geometry[3]
        self.last_ticks = self.last_rate = self.origin = None
        self.since = None

    def wheels(self, now, ticks):
        if (
            self.last_ticks is None
            or not 0 <= now - self.last_ticks <= 0.18
            or max(abs(x - y) for x, y in zip(ticks, self.origin)) * self.metres_per_tick > 0.002
        ):
            self.origin = ticks
            self.since = now
        self.last_ticks = now

    def gyro(self, now, rates):
        if self.last_rate is None or not 0 <= now - self.last_rate <= 0.18:
            self.since = now
        self.last_rate = now
        if not math.hypot(*rates) <= 0.06:
            self.since = now

    def fresh(self, now):
        return all(
            last is not None and 0 <= now - last <= 0.18
            for last in (self.last_ticks, self.last_rate)
        )

    def quiet(self, now):
        return (
            self.since is not None
            and self.fresh(now)
            and min(self.last_ticks, self.last_rate) - self.since >= ROVER_DWELL_S
        )


@dataclass(frozen=True)
class Contacts:
    supported: bool
    attached: bool
    line_clear: bool

    @property
    def free(self):
        return self.supported and self.line_clear and not self.attached


class ContactPins:
    """Normally open proof contacts wire the configured BCM inputs to ground when true."""

    def __init__(self, pins, factory=None):
        if (
            len(pins) != 3
            or len(set(pins)) != 3
            or any(type(p) is not int or not 2 <= p <= 27 for p in pins)
        ):
            raise ValueError(
                "Supply three distinct BCM input pins for support, attachment and line clear"
            )
        if factory is None:
            from gpiozero import DigitalInputDevice

            factory = DigitalInputDevice
        self.inputs = []
        try:
            for pin in pins:
                self.inputs.append(factory(pin, pull_up=True))
        except Exception:
            self.close()
            raise

    def read(self):
        return Contacts(*(bool(pin.is_active) for pin in self.inputs))

    def close(self):
        for pin in self.inputs:
            pin.close()
        self.inputs.clear()


def inside_pad(landing, margin_m):
    """Conservative support test until actual loaded contact offsets are surveyed."""
    if not 0 <= margin_m < 1:
        raise ValueError("Invalid support margin")
    for sign in ((1, 1), (-1, 1), (1, -1), (-1, -1)):
        if landing.edge_gap(HALF_PLANE * sign) + ROVER_RADIUS < margin_m:
            raise ValueError("Cannot verify aircraft support inside surveyed DLZ")


def check_release_fit(landing, dock_xy, margin_m):
    """Check the footprint at the dock before lowering, independent of the travel reserve."""
    gap = landing.edge_gap(dock_xy)
    if not math.isfinite(gap) or not 0 <= margin_m < 1 or gap < margin_m:
        raise ValueError("Cannot verify release footprint inside surveyed DLZ")


def check_prior(record, mission):
    """A saved pose alone cannot establish that SAE accepted the prior delivery."""
    prior = mission.get("prior")
    if (
        not isinstance(prior, dict)
        or not isinstance(record, dict)
        or (
            not prior.get("attempt_id")
            or prior.get("attempt_id") == mission.get("attempt_id")
            or prior.get("attempt_id") != record.get("attempt_id")
            or prior.get("saved_utc") != record.get("saved_utc")
            or not record.get("saved_utc")
            or prior.get("payload_id") != record.get("payload_id")
            or prior.get("eligible") is not True
            or prior.get("still_supported") is not True
        )
    ):
        raise ValueError("Need a different, eligible previous delivery still supported on this DLZ")


class Permission:
    """Local sequencing only. No arming, disarming, servo or winch actions."""

    def __init__(self, mission, payload_id, returning, geometry, prior=None, exchange_id=""):
        if (
            not isinstance(mission, dict)
            or not isinstance(mission.get("attempt_id"), str)
            or not mission["attempt_id"].strip()
        ):
            raise ValueError("Need a preflight mission with a fresh attempt ID")
        self.attempt = mission["attempt_id"]
        if (
            mission.get("payload_id") != payload_id
            or type(mission.get("payload_id")) is not int
            or mission.get("role") != ("capture" if returning else "delivery")
            or mission.get("exchange_id", "") != exchange_id
        ):
            raise ValueError("Mission role, rover or exchange mismatch")
        if prior is not None and not returning and not exchange_id:
            raise ValueError("A waiting peer requires an exchange ID")
        if returning or exchange_id:
            check_prior(prior, mission)
        if not returning and mission.get("delivery_motion_approved") is not True:
            raise ValueError(
                "Clarify post-release driving with SAE before enabling delivery motion"
            )
        if mission.get("calibration_verified") is not True:
            raise ValueError(
                "Verify rover dimensions, sensors, camera and aircraft mount before driving"
            )
        self.lowering_margin_m = mission.get("lowering_margin_m", 0.0)
        if type(self.lowering_margin_m) not in (int, float) or not 0 <= self.lowering_margin_m < 1:
            raise ValueError("Invalid lowering margin")
        self.flight = FlightWindow(mission.get("aircraft_id"), mission.get("reserve_s", math.nan))
        self.imu = ImuRest()
        self.frames = DriveFrames()
        self.rover = RoverRest(geometry)
        self.returning = returning
        self.steady_since = self.reference = None
        self.allow_lower = self.released = False
        self.clear_since = self.last_sample = None
        self.dock_views = []
        self.fault = ""

    def observe_dock(self, stamp, now, valid):
        if not valid or stamp <= 0 or not math.isfinite(now):
            self.dock_views.clear()
        elif not self.dock_views or stamp > self.dock_views[-1][0]:
            self.dock_views = (self.dock_views + [(stamp, now)])[-3:]

    def dock_seen(self, now):
        return (
            len(self.dock_views) >= 2
            and 0 <= now - self.dock_views[-1][1] <= 0.25
            and 0 <= now - self.dock_views[-2][1] <= 0.50
        )

    def check_aircraft(self, ground, landing, now):
        if self.fault:
            raise ValueError(self.fault)
        ground.check(now)
        inputs = ground.inputs
        attitude_us = inputs["attitude"][1].timestamp
        self.flight.check(now, attitude_us)
        self.imu.check(now, attitude_us)
        gps = inputs["gps"][1]
        land = inputs["land"][1]
        if (
            not gps.vel_ned_valid
            or not 0 <= gps.vel_m_s <= 0.10
            or land.horizontal_movement
            or land.vertical_movement
            or land.rotational_movement
            or not land.ground_contact
        ):
            raise ValueError("Aircraft still moving or no ground contact")
        inside_pad(landing, 0.035)
        if self.reference is None:
            self.reference = landing
            self.steady_since = now, attitude_us
        if (
            np.linalg.norm(landing.center - self.reference.center) >= 0.035
            or np.linalg.norm(landing.rotation[:, 0] - self.reference.rotation[:, 0]) >= 0.04
        ):
            raise ValueError("Aircraft changed position or heading")
        if (
            min(now - self.steady_since[0], (attitude_us - self.steady_since[1]) / 1e6)
            < AIRCRAFT_DWELL_S
        ):
            return False
        return True

    def check_lowering(self, landing, dock_xy, eph):
        # The aircraft can be fully supported with A hanging over the rim.
        # Use the live fix until detachment. The configured allowance covers
        # total position error, including the mount and release repeatability.
        if not self.returning and not self.released:
            if not 0 < eph <= 0.035:
                raise ValueError("Invalid horizontal accuracy for lowering")
            check_release_fit(landing, dock_xy, max(eph, self.lowering_margin_m))

    def reset_wait(self):
        self.steady_since = self.reference = self.clear_since = self.last_sample = None
        self.dock_views.clear()

    def sample(self, now, contacts):
        if self.last_sample is not None and not 0 <= now - self.last_sample <= IMU_MAX_GAP_S:
            self.clear_since = None
            if self.allow_lower or self.released:
                raise ValueError("Missed mechanism input deadline")
        self.last_sample = now
        if (self.allow_lower or self.released) and not self.rover.fresh(now):
            raise ValueError("Lost rover feedback during release")
        if contacts.attached and contacts.line_clear:
            raise ValueError("Contradictory tether switches")
        if not self.returning and not self.allow_lower and not self.released:
            if contacts.attached and self.rover.quiet(now):
                self.allow_lower = True
            return False
        if self.allow_lower and not contacts.attached:
            self.released = True
            self.allow_lower = False
            self.dock_views.clear()
        if self.released and contacts.attached:
            raise ValueError("Tether reattached")
        if not contacts.free:
            self.clear_since = None
        elif self.clear_since is None:
            self.clear_since = now
        stable = self.clear_since is not None and now - self.clear_since >= ROVER_DWELL_S
        return (
            stable
            and self.rover.quiet(now)
            and (self.returning or (self.released and self.dock_seen(now)))
        )

    def require_clear(self, now, contacts):
        if (
            not contacts.free
            or self.last_sample is None
            or not 0 <= now - self.last_sample <= IMU_MAX_GAP_S
        ):
            raise ValueError("Lost support, clear line or mechanism heartbeat")
        self.last_sample = now

    def winch_ready(self, now):
        return (
            self.returning
            and self.rover.quiet(now)
            and self.dock_seen(now)
            and not self.fault
            and not self.flight.fault
        )
