"""Test a complete landing permission sequence with both clocks under test control."""

import math
import unittest
from types import SimpleNamespace

from test_payload_interlock import reports
from test_payload_parking import MOUNT, aircraft, survey

# isort: split
from payload.delivery import Delivery
from payload.dlz import Landing
from payload.imu_rest import ImuRest
from payload.interlock import GroundCheck
from payload.permission import (
    CameraStream,
    ContactPins,
    Contacts,
    DriveFrames,
    FlightWindow,
    Permission,
    RoverRest,
    inside_pad,
)
from payload.pilot import Calibration

GEOMETRY = Calibration().geometry
ATTACHED = Contacts(False, True, False)
FREE = Contacts(True, False, True)
MISSION = dict(
    attempt_id="new",
    aircraft_id=1,
    payload_id=0,
    reserve_s=40,
    role="delivery",
    delivery_motion_approved=True,
    calibration_verified=True,
)


def stream(window, seconds, airborne, armed, source=None, sysid=1):
    msgs = reports(seconds if source is None else source)
    status = msgs["status"]
    status.ARMING_STATE_ARMED = 2
    status.arming_state = 2 if armed else 1
    status.system_id = sysid
    land = msgs["land"]
    land.at_rest = land.landed = land.ground_contact = not airborne
    window.receive("status", status, seconds)
    window.receive("land", land, seconds)


def flight(window):
    stream(window, 1, False, False)
    stream(window, 2, False, True)
    stream(window, 3, True, True)
    stream(window, 4, True, True)
    stream(window, 5, False, False)


def imu(t, **changes):
    values = dict(
        timestamp=round(t * 1e6),
        gyro_calibration_count=0,
        accel_calibration_count=0,
        gyro_clipping=0,
        accelerometer_clipping=0,
        accelerometer_m_s2=[0.0, 0.0, -9.81],
        gyro_rad=[0, 0, 0],
        gyro_integral_dt=10000,
        accelerometer_integral_dt=10000,
        accelerometer_timestamp_relative=0,
    )
    return SimpleNamespace(**{**values, **changes})


def settled(guard):
    for i in range(20):
        guard.update(imu(1 + i / 10), 1 + i / 10)
    guard.check(2.9, 2_900_000)


def rest(gate, t, gyro=0, count=0):
    gate.rover.wheels(t, (count, 0))
    gate.rover.gyro(t, (0, 0, gyro))


def landing(position=(0, 0), yaw=0):
    return Landing(survey(), aircraft(position, yaw), Delivery(0, [0, 0, 0], MOUNT))


class FlightTests(unittest.TestCase):
    def test_no_bench_release_or_partial_flight(self):
        for schedule in (
            [(1, False, False), (5, False, False)],
            [(1, True, True), (3, True, True), (4, False, False)],
            [(1, False, False), (2, True, True), (2.9, True, True), (4, False, False)],
            [(1, False, False), (2, True, True), (6, True, True), (7, False, False)],
            [(1, False, False), (2, True, True), (3, True, True), (5, False, True)],
        ):
            window = FlightWindow(1, 40)
            for item in schedule:
                stream(window, *item)
            with self.assertRaises(ValueError):
                window.check(8, 8_000_000)

    def test_identity_restart_rearm_and_deadline(self):
        for bad in (dict(sysid=2), dict(source=2), dict(armed=True)):
            window = FlightWindow(1, 40)
            flight(window)
            window.check(6, 6_000_000)
            stream(window, 6, False, bad.pop("armed", False), **bad)
            stream(window, 7, False, False)
            with self.assertRaises(ValueError):
                window.check(7, 7_000_000)
        for t, stamp in ((202, 6_000_000), (6, 202_000_000)):
            window = FlightWindow(1, 40)
            flight(window)
            window.check(201.9, 201_900_000)
            with self.assertRaisesRegex(ValueError, "reserve"):
                window.check(t, stamp)

    def test_imu_reset_vibration_or_stale(self):
        for d in (
            dict(gyro_rad=[0.07, 0, 0]),
            dict(gyro_rad=[math.nan, 0, 0]),
            dict(accelerometer_m_s2=[1.0, 0.0, -9.76]),
            dict(accel_calibration_count=1),
            dict(gyro_clipping=2),
            dict(accelerometer_clipping=1),
            dict(gyro_integral_dt=0),
            dict(timestamp=100),
            dict(timestamp=3_300_000),
            dict(accelerometer_timestamp_relative=100_000),
        ):
            guard = ImuRest()
            settled(guard)
            guard.update(imu(3, **d), 3)
            with self.assertRaises(ValueError):
                guard.check(3, 3_000_000)
        for t, stamp in ((3.1, 2_900_000), (2.9, 3_200_000)):
            guard = ImuRest()
            settled(guard)
            guard.update(imu(2.9), t)
            with self.assertRaisesRegex(ValueError, "stale"):
                guard.check(t, stamp)

    def test_source_and_arrival_clock_dwell(self):
        guard = ImuRest()
        for i in range(20):
            guard.update(imu(1 + i / 10), 1 + i / 1000)
        with self.assertRaisesRegex(ValueError, "settle"):
            guard.check(1.02, 2_900_000)

    def test_detector_rate_both_clocks(self):
        for interval, expected in ((0.1, True), (0.2, True), (0.25, False), (0.5, False)):
            stream = CameraStream()
            for i in range(10):
                t = 1 + i * interval
                stream.observe(round(t * 1e9), t + 0.1, 0.1)
            self.assertEqual(stream.ready(t + 0.11), expected)
            self.assertFalse(stream.ready(t + 0.5))
            stream.observe(round((t + interval) * 1e9), t + interval + 0.2, 0.2)
            self.assertFalse(stream.ready(t + interval + 0.2))
        for i in range(30):
            stream.observe(1, 1, 0)
        self.assertFalse(stream.ready(1))

    def test_camera_timing_at_drive_ticks(self):
        # A 70 ms detector at 6 Hz and this clock offset misses every third deadline.
        for fps, latency, offset, expected in (
            (5, 0.05, 0.025, True),
            (6, 0.07, 0.025, False),
            (10, 0.10, 0.075, False),
            (10, 0.10, 0.025, True),
            (10, 0.05, 0.075, True),
        ):
            with self.subTest(fps=fps, latency=latency, phase=offset):
                stream = DriveFrames()
                image = 0
                for tick in range(101):
                    t = 1 + tick * 0.025 + offset
                    while 1 + image / fps + latency <= t:
                        shutter = 1 + image / fps
                        stream.observe(round(shutter * 1e9), shutter + latency, latency)
                        image += 1
                    stream.poll(t)
                self.assertTrue(stream.incoming.ready(t))
                self.assertEqual(stream.ready(t), expected)
                if expected:
                    self.assertEqual(stream.timing_failure(t), "")
                else:
                    self.assertIn("drive ticks", stream.timing_failure(t))
                stream.observe(10**10, t, 0.25)
                self.assertFalse(stream.ready(t))
                self.assertFalse(stream.usable.frames)

    def test_camera_gap_diagnostic_preserves_history(self):
        stream = DriveFrames()
        self.assertEqual(stream.timing_failure(1), "detector has no timely results")
        for i in range(7):
            t = 1 + i / 10
            stream.observe(round(t * 1e9), t, 0.0)
            stream.poll(t)
        self.assertTrue(stream.ready(t))
        windows = (list(stream.incoming.frames), list(stream.usable.frames))
        self.assertEqual(
            stream.timing_failure(t + 0.31),
            "detector 7/7 results, gap 310 ms, image span 600 ms, sample span 600 ms",
        )
        self.assertEqual(windows, (list(stream.incoming.frames), list(stream.usable.frames)))
        self.assertFalse(stream.ready(t + 0.31))

    def test_lowering_checks_the_rover_before_the_first_wheel_command(self):
        # Seed 360101. The reported dock has 13.8 mm to spare but
        # the loaded release was already 9.3 mm past the actual edge.
        site = landing((0.84211757, 0.49959144), 2.79430471)
        dock = (-0.28, 0.0)
        inside_pad(site, 0.035)
        self.assertAlmostEqual(site.edge_gap(dock), 0.0138, places=4)
        gate = Permission(MISSION, 0, False, GEOMETRY)
        gate.check_lowering(site, dock, 0.010)
        gate.allow_lower = True
        with self.assertRaisesRegex(ValueError, "release footprint"):
            gate.check_lowering(site, dock, 0.020)
        with self.assertRaisesRegex(ValueError, "horizontal"):
            gate.check_lowering(site, dock, math.nan)

        gate = Permission(dict(MISSION, lowering_margin_m=0.052), 0, False, GEOMETRY)
        with self.assertRaisesRegex(ValueError, "release footprint"):
            gate.check_lowering(site, dock, 0.010)
        gate.check_lowering(landing(), dock, 0.010)
        gate.released = True
        gate.check_lowering(site, dock, 0.020)
        for margin in (-0.1, True, None, "0.01", math.nan, math.inf, 1.0):
            with self.assertRaisesRegex(ValueError, "lowering margin"):
                Permission(dict(MISSION, lowering_margin_m=margin), 0, False, GEOMETRY)

    def test_ground_and_support(self):
        inside_pad(landing(), 0.035)
        with self.assertRaisesRegex(ValueError, "support"):
            inside_pad(landing((1.16, 0)), 0.035)
        gate = Permission(MISSION, 0, False, GEOMETRY)
        flight(gate.flight)
        ground = GroundCheck()
        site = landing()
        for i in range(42):
            t = 5 + i / 10
            gate.imu.update(imu(t), t)
            msgs = reports(t)
            land = msgs["land"]
            land.horizontal_movement = land.vertical_movement = land.rotational_movement = False
            land.ground_contact = True
            msgs["gps"].vel_ned_valid = True
            msgs["gps"].vel_m_s = 0.0
            for key, msg in msgs.items():
                ground.receive(key, msg, t)
            if i < 15:
                with self.assertRaises(ValueError):
                    gate.check_aircraft(ground, site, t)
            elif i < 30:
                self.assertFalse(gate.check_aircraft(ground, site, t))
            else:
                self.assertTrue(gate.check_aircraft(ground, site, t))
        with self.assertRaisesRegex(ValueError, "changed"):
            gate.check_aircraft(ground, landing((0.04, 0)), t)
        land.rotational_movement = True
        with self.assertRaisesRegex(ValueError, "moving"):
            gate.check_aircraft(ground, site, t)


class MechanismTests(unittest.TestCase):
    def setUp(self):
        self.gate = Permission(MISSION, 0, False, GEOMETRY)

    def test_gated_physical_release(self):
        g = self.gate
        for i in range(20):
            t = 1 + i / 10
            rest(g, t)
            self.assertFalse(g.sample(t, FREE if i < 10 else ATTACHED))
            self.assertEqual(g.allow_lower, i >= 10)
        g.observe_dock(1, 2.8, True)
        g.observe_dock(2, 2.9, True)
        for i in range(6):
            t = 3 + i / 10
            rest(g, t)
            self.assertFalse(g.sample(t, FREE))
        self.assertTrue(g.released)
        g.observe_dock(3, t, True)
        g.observe_dock(3, t, True)
        self.assertFalse(g.sample(t, FREE))
        g.observe_dock(4, t, True)
        self.assertTrue(g.sample(t, FREE))
        g.require_clear(t, FREE)
        for sample in (ATTACHED, Contacts(True, False, False), Contacts(False, False, True)):
            with self.assertRaises(ValueError):
                g.require_clear(t, sample)
        with self.assertRaises(ValueError):
            g.require_clear(t + 0.2, FREE)
        with self.assertRaisesRegex(ValueError, "reattached"):
            g.sample(t, ATTACHED)

    def test_missing_feedback_and_pin_deadline(self):
        for a, b in ((1.1, False), (1.3, True)):
            g = Permission(MISSION, 0, False, GEOMETRY)
            for i in range(11):
                t = i / 10
                rest(g, t)
                g.sample(t, ATTACHED)
            if b:
                rest(g, a)
            else:
                g.sample(a, ATTACHED)
                a = 1.2
            with self.assertRaises(ValueError):
                g.sample(a, ATTACHED)
        with self.assertRaisesRegex(ValueError, "Contradictory"):
            self.gate.sample(1, Contacts(True, True, True))

    def test_winch_needs_still_encoders_gyro_and_fresh_views(self):
        g = self.gate
        g.returning = True
        for i in range(11):
            t = 1 + i / 10
            rest(g, t)
            g.observe_dock(i, t, True)
        self.assertTrue(g.winch_ready(2))
        self.assertFalse(g.winch_ready(2.3))
        rest(g, 2.05, gyro=0.2)
        self.assertFalse(g.winch_ready(2.05))
        for i in range(7):
            t = 2.1 + i / 10
            rest(g, t)
        self.assertFalse(g.winch_ready(t))
        g.observe_dock(11, t - 0.1, True)
        g.observe_dock(12, t, True)
        self.assertTrue(g.winch_ready(t))
        rest(g, t, count=40)
        self.assertFalse(g.winch_ready(t))

    def test_prior_record_and_permissions(self):
        old = dict(payload_id=1, attempt_id="old", saved_utc="recorded")
        prior = dict(old, eligible=True, still_supported=True)
        ok = dict(MISSION, role="capture", payload_id=1, prior=prior)
        capture = Permission(ok, 1, True, GEOMETRY, old)
        capture.check_lowering(landing((-0.855, 0)), (-0.28, 0), 0.035)
        for key, value in (
            ("attempt_id", "new"),
            ("saved_utc", "other"),
            ("eligible", 1),
            ("still_supported", False),
        ):
            with self.assertRaises(ValueError):
                Permission(dict(ok, prior={**prior, key: value}), 1, True, GEOMETRY, old)
        for key, value in (
            ("reserve_s", math.nan),
            ("aircraft_id", True),
            ("calibration_verified", False),
            ("delivery_motion_approved", False),
        ):
            with self.assertRaises(ValueError):
                Permission({**MISSION, key: value}, 0, False, GEOMETRY)
        with self.assertRaises(ValueError):
            Permission(MISSION, 0, False, GEOMETRY, old)

    def test_gpio_contacts_and_cleanup(self):
        pins = []

        class Pin:
            def __init__(self, pin, *, pull_up):
                self.is_active = pin != 3
                self.closed = False
                pins.append(self)

            def close(self):
                self.closed = True

        contact = ContactPins([2, 3, 4], factory=Pin)
        self.assertEqual(contact.read(), FREE)
        contact.close()
        self.assertTrue(all(p.closed for p in pins))
        for p in ([1, 1, 1], [2, 3, 28], [3, 3, 4], [-1, -1, -1]):
            with self.assertRaises(ValueError):
                ContactPins(p, factory=Pin)
        self.assertFalse(RoverRest(GEOMETRY).quiet(1))


if __name__ == "__main__":
    unittest.main()
