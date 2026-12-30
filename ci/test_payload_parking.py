"""Exercise the actual embedded pilot and companion handoff without ROS or Gazebo."""

import csv
import ctypes
import json
import math
import subprocess
import sys
import tempfile
import unittest
from dataclasses import replace
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
PKG = ROOT / "ros_ws/src/sae/payload"
COMPONENTS = ROOT / "payload_controller/components"
sys.path.insert(0, str(PKG))
sys.path.insert(0, str(ROOT / "analysis/delivery-replay"))

from odometry import fit  # noqa: E402
from payload.delivery import Aircraft, Delivery, metres_per_degree  # noqa: E402
from payload.dlz import (  # noqa: E402
    EDGE_RESERVE,
    HALF_PLANE,
    PARK_GAP,
    ROVER_RADIUS,
    SPAR_OFFSET,
    Survey,
    airframe_gap,
    planar_rotation,
)
from payload.pilot import Parking  # noqa: E402

ORIGIN = np.array([40.0, -75.0])
MOUNT = [math.sqrt(0.5), 0, math.sqrt(0.5), 0]


def coords(xy):
    return ORIGIN + np.asarray(xy)[::-1] / metres_per_degree(ORIGIN[0])


def aircraft(xy, yaw=0, now=1.0):
    c, s = math.cos(yaw / 2) / 2, math.sin(yaw / 2) / 2
    gps = coords(np.array(xy) + planar_rotation(yaw) @ SPAR_OFFSET)
    return Aircraft(*gps, 6, round(now * 1e6), round(now * 1e6), (c + s, -c + s, c + s, c - s))


def survey(angle=0):
    return Survey(
        [
            coords(planar_rotation(angle) @ (1.2192 * np.array(p)))
            for p in [(-1, -1), (1, -1), (1, 1), (-1, 1)]
        ]
    )


class OdometryTest(unittest.TestCase):
    def setUp(self):
        with (ROOT / "analysis/delivery-replay/data/synthetic-tracks.csv").open() as source:
            self.rows = list(csv.DictReader(source))

    def test_measured_straights_turns_and_arcs(self):
        report = fit(self.rows, 617)
        p = report["candidate"]
        self.assertAlmostEqual(p["wheel_radius_m"], 0.0155, places=6)
        self.assertAlmostEqual(p["track_m"], 0.17, places=5)
        self.assertAlmostEqual(p["axle_ahead_m"], 0.008, places=5)
        self.assertLess(report["check_max_xy_m"], 0.00002)
        self.assertLess(report["check_max_yaw_rad"], 0.00002)
        self.assertAlmostEqual(report["check_max_gyro_rad_s"], 0.003, places=5)

    def test_independent_validation(self):
        original = fit(self.rows, 617)["candidate"]
        self.rows[-1]["x_m"] = "-0.266"
        self.assertEqual(fit(self.rows, 617)["candidate"], original)
        for key, value in (
            ("x_m", "-0.225"),
            ("left_ticks", "-2400"),
            ("right_ticks", "10.5"),
            ("yaw_rad", "nan"),
            ("gyro_rad", "0.82"),
            ("duration_s", "0"),
            ("use", "fit"),
        ):
            with self.subTest(key=key), self.assertRaises(ValueError):
                fit([*self.rows[:-1], {**self.rows[-1], key: value}], 617)

    def test_missing_turn_direction_or_validation_fails(self):
        for rows in (self.rows[1:], self.rows[:3] + self.rows[4:], self.rows[:4]):
            with self.assertRaises(ValueError):
                fit(rows, 617)
        with self.assertRaises(ValueError):
            fit(self.rows, 0)


class ControllerTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.folder = tempfile.TemporaryDirectory()
        cls.addClassCleanup(cls.folder.cleanup)
        path = Path(cls.folder.name) / "test.so"
        util = COMPONENTS / "util"
        subprocess.run(
            [
                "g++",
                "-std=c++17",
                "-O2",
                "-Wall",
                "-Wextra",
                "-Werror",
                "-shared",
                "-fPIC",
                "-I",
                COMPONENTS / "payload",
                "-I",
                util,
                "-I",
                COMPONENTS / "drivers/motor",
                PKG / "parking_api.cpp",
                COMPONENTS / "payload/parking.cpp",
                COMPONENTS / "payload/routes.cpp",
                COMPONENTS / "payload/capture.cpp",
                ROOT / "analysis/delivery-replay/drive.cpp",
                util / "pwmcontroller.cpp",
                util / "feedforward.cpp",
                util / "pid.cpp",
                "-x",
                "c++",
                "-",
                "-o",
                path,
            ],
            check=True,
            input=b"""
#include "parking.hpp"
extern "C" bool swept_wing(float ax, float ay, float bx, float by, float gap)
{
    return parking::crosses_wing({ax, ay}, {bx, by}, gap);
}
""",
        )
        cls.lib = ctypes.CDLL(str(path))


class ParkingTests(ControllerTest):
    def launch(self, pos=(0, 0), yaw=0, pad=None):
        delivery = Delivery(3, [0, 0, 0], MOUNT)
        return Parking(self.lib, pad or survey(), delivery, aircraft(pos, yaw), [-0.28, 0, 0])

    def test_segment_clearance_at_wings_and_fin_tips(self):
        swept = self.lib.swept_wing
        swept.argtypes = [ctypes.c_float] * 5
        swept.restype = ctypes.c_bool
        # Cross the straight edge, start or finish inside it, and pivot
        # on the spot just outside the rounded corner.
        top = HALF_PLANE[1] + ROVER_RADIUS + 0.10
        self.assertTrue(swept(-1, top, 1, top, 0.10))
        self.assertFalse(swept(-1, top + 0.0001, 1, top + 0.0001, 0.10))
        self.assertTrue(swept(0, 0, 0.8, 0.8, 0.10))
        self.assertTrue(swept(0.8, 0.8, 0, 0, 0.10))
        outside = HALF_PLANE + (ROVER_RADIUS + 0.1001) / math.sqrt(2)
        self.assertFalse(swept(*outside, *outside, 0.10))

        # Independent check of the closest point by interval search.
        # Ask on both sides of the true gap so a square inflation, a
        # missed tip or checking only endpoints cannot pass by accident.
        points = np.random.default_rng(74).uniform(-1.2, 1.2, (2, 4096, 2))
        start, end = points
        left, right = start, end

        def obstacle_distance(xy):
            return np.linalg.norm(np.maximum(np.abs(xy) - HALF_PLANE, 0), axis=1)

        for _ in range(44):
            third = (right - left) / 3
            closer = obstacle_distance(left + third) < obstacle_distance(right - third)
            left = np.where(closer[:, None], left, left + third)
            right = np.where(closer[:, None], right - third, right)
        gap = obstacle_distance(0.5 * (left + right)) - ROVER_RADIUS
        for a, b, margin in zip(start, end, gap):
            if margin > 0.0001:
                self.assertFalse(swept(*a, *b, margin - 0.0001))
            self.assertTrue(swept(*a, *b, max(0, margin + 0.0001)))

    def test_rotated_survey_and_relanding(self):
        zone = survey(0.5)
        p = self.launch((0.15, 0.2), 0.65, zone)
        np.testing.assert_allclose(p.landing.center, [0.15, 0.2], atol=1e-5)
        enu = p.landing.enu(p.target)
        self.assertGreater(zone.edge_gap(enu), EDGE_RESERVE)
        self.assertGreater(airframe_gap(p.target), PARK_GAP)
        lat, lon = coords(enu)
        saved = dict(latitude_deg=lat, longitude_deg=lon)
        new = self.launch((0.32, -0.1), -0.35, zone)
        np.testing.assert_allclose(zone.capture_position(saved), enu, atol=1e-5)
        self.assertGreater(math.dist(new.landing.local(enu), p.target), 0.3)
        with self.assertRaises(ValueError):
            zone.capture_position(dict(latitude_deg=41, longitude_deg=-75))

    def test_invalid_corners(self):
        for corners in [survey().wgs84[[0, 2, 1, 3]], [[40, -75]] * 4, [[math.nan, 0]] * 4]:
            with self.assertRaises(ValueError):
                Survey(corners)

    def test_each_edge_facing_in_and_out(self):
        for i in range(4):
            yaw = i * math.pi / 2
            pos = planar_rotation(yaw) @ [1.2192, 0]
            p = self.launch(pos, yaw)
            self.assertGreater(p.landing.edge_gap(p.target), EDGE_RESERVE)
            with self.assertRaises(ValueError):
                self.launch(pos, yaw + math.pi)

    def test_blind_reverse_bounded_and_latched(self):
        p = self.launch()
        for i in range(40):
            now = 1 + i / 10
            command = p.step(now, [-43 * i] * 2, 0, aircraft([0, 0], now=now), None)
            if p.phase == "hold":
                break
            self.assertTrue(-7 <= command[0] < 0)
            self.assertEqual(command[0], command[1])
        self.assertEqual(command, (0, 0))
        self.assertLess(abs(p.xy[0] + 0.28), 0.25)
        self.assertEqual(p.step(6, [0, 0], 0, aircraft([0, 0]), None), (0, 0))
        with self.assertRaises(ValueError):
            p.save(6, self.folder.name)

    def test_faults_stop_immediately(self):
        gps = aircraft([0, 0])
        for now, ticks, gyro, data in [
            (1.1, [0, 0], 0, replace(gps, fix_type=5)),
            (1.1, [0, 0], math.nan, gps),
            (1.1, [0, 800], 0, gps),
            (1.3, [0, 0], 0, gps),
            (1.1, [0, 0], 0, aircraft([0.1, 0])),
        ]:
            p = self.launch()
            p.step(1, [0, 0], 0, gps, None)
            self.assertEqual(p.step(now, ticks, gyro, data, None), (0, 0))
            self.assertEqual(p.phase, "hold")

    def test_camera_jump_and_short_then_long_loss(self):
        p = self.launch()
        for i in range(16):
            now = 1 + i / 10
            vision = (
                (int(now * 1e9), np.array([-0.28 if i == 0 else -1, 0, -0.06]), 0, [20, 21])
                if i < 2
                else None
            )
            command = p.step(now, [-30 * i] * 2, 0.02, aircraft([0, 0], now=now), vision)
            if i == 1:
                self.assertFalse(p.fix)
                self.assertLess(abs(p.xy[0]), 0.3)
            if i == 6:
                self.assertLess(p.xy[0], -0.3)
                self.assertLess(p.xy[1], 0)
                self.assertLess(command[0], 0)
        self.assertEqual(p.phase, "hold")
        self.assertEqual(command, (0, 0))

    def test_stationary_window_and_capture_record(self):
        p = self.launch()
        # Follow the commanded wheel targets with an ideal differential drive.
        xy = np.array([-0.28, 0])
        yaw = 0
        ticks = np.zeros(2)
        gyro = 0
        for i in range(340):
            now = 1 + i / 10
            base = np.r_[xy - SPAR_OFFSET, -0.0644]
            vision = (
                (round(now * 1e9), base, yaw, [20, 21]) if i % 2 == 0 and xy[0] < -0.36 else None
            )
            left, right = p.step(now, np.rint(ticks), gyro, aircraft([0, 0], now=now), vision)
            if p.ready:
                break
            self.assertNotEqual(p.phase, "hold", p.reason)
            gyro = (right - left) * 0.01611839 / 0.12132
            ticks += np.array([left, right]) * 0.1 * 617 / math.tau
            xy += planar_rotation(yaw + 0.05 * gyro) @ [
                (0.01611839 * 0.05) * (left + right),
                -0.00425 * gyro,
            ]
            yaw += 0.1 * gyro
        self.assertTrue(p.ready)
        self.assertEqual((left, right), (0, 0))
        record = json.loads(p.save(now, self.folder.name, simulation=True).read_text())
        self.assertTrue(record["simulation_only"])
        np.testing.assert_allclose(
            Survey(record["dlz_corners_deg"]).capture_position(record), xy, atol=0.001
        )
        with self.assertRaises(ValueError):
            p.save(now, self.folder.name)

    def test_drive_watchdog(self):
        step = self.lib.step_drive
        step.argtypes = [ctypes.c_int64, *([ctypes.c_double] * 7), ctypes.POINTER(ctypes.c_double)]
        step.restype = None
        output = (ctypes.c_double * 4)()

        def run(us, speed, seq):
            step(us, speed, speed, seq, 0, 0, 0, 0, output)
            return output[0]

        self.assertEqual(run(100000, -3, 2), 0)
        self.assertEqual(run(200000, 0, 1), 0)
        self.assertLess(run(300000, -3, 2), 0)
        self.assertEqual(run(700000, -3, 3), 0)
        self.assertEqual(run(800000, -3, 4), 0)
        run(900000, 0, 1)
        self.assertEqual(run(1000000, 8, 2), 0)
        run(1100000, 0, 1)
        self.assertEqual(run(1200000, math.nan, 2), 0)


if __name__ == "__main__":
    unittest.main()
