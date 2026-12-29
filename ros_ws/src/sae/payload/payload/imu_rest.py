"""Lightweight aircraft settling check for live PX4 data and offline log playback."""

import math

AIRCRAFT_DWELL_S = 1.5
IMU_MAX_GAP_S = 0.15
GRAVITY_M_S2 = 9.80665


class ImuRest:
    """Require uninterrupted quiet data on both the source and arrival clocks."""

    def __init__(self):
        self.last = self.begin = self.calibration = None
        self.accel = None
        self.reason = "Missing aircraft IMU"

    def update(self, msg, now):
        t = msg.timestamp
        if self.last and self.last[0] == t:
            return
        previous, self.last = self.last, (t, now)
        counts = (msg.gyro_calibration_count, msg.accel_calibration_count)
        gap = previous is not None and not (
            0 < t - previous[0] <= IMU_MAX_GAP_S * 1e6
            and 0 <= now - previous[1] <= IMU_MAX_GAP_S
            and self.calibration == counts
        )
        self.calibration = counts
        a = tuple(msg.accelerometer_m_s2)
        if (
            gap
            or t <= 0
            or msg.gyro_clipping
            or msg.accelerometer_clipping
            or not 0 < msg.gyro_integral_dt <= 100_000
            or not 0 < msg.accelerometer_integral_dt <= 100_000
            or abs(msg.accelerometer_timestamp_relative) > 50_000
        ):
            self.reason = "Aircraft IMU invalid, reset or interrupted"
        elif (
            not math.hypot(*msg.gyro_rad) <= 0.06
            or not abs(math.hypot(*a) - GRAVITY_M_S2) <= 0.55
            or (self.accel is not None and not math.dist(a, self.accel) <= 0.65)
        ):
            self.reason = "Aircraft IMU indicates motion"
        else:
            if self.begin is None:
                self.begin = self.last
                self.accel = a
            self.reason = ""
            return
        self.begin = self.accel = None

    def check(self, now, attitude_us):
        if self.reason:
            raise ValueError(self.reason)
        if not (
            0 <= now - self.last[1] <= IMU_MAX_GAP_S
            and abs(attitude_us - self.last[0]) <= IMU_MAX_GAP_S * 1e6
        ):
            raise ValueError("Aircraft IMU stale or unsynchronized")
        if (
            min(self.last[1] - self.begin[1], (self.last[0] - self.begin[0]) / 1e6)
            < AIRCRAFT_DWELL_S
        ):
            raise ValueError("Waiting for aircraft IMU to settle")
