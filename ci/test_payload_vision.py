"""Camera geometry, timing and Pi-side delivery checks with no ROS or Gazebo."""

import math
import sys
import unittest
from itertools import cycle
from types import SimpleNamespace
from unittest.mock import patch

import cv2
import numpy as np
from test_payload_capture import DOCK, record
from test_payload_parking import MOUNT, PKG, ROOT, ControllerTest, aircraft, survey

sys.path.insert(0, str(ROOT / "analysis/delivery-replay"))

# isort: split
from mission import MODEL, support_gap, time_budget
from mount import board_points, extrinsics
from payload.capture import capture_pose
from payload.delivery import Delivery, FrontCamera
from payload.dlz import PARK_GAP, SPAR_OFFSET, airframe_gap, planar_rotation
from payload.pilot import Calibration, Parking
from payload.tag_image import band, detect, image_view
from payload.tag_map import load_tag_map
from worker import Worker


class TimingTests(unittest.TestCase):
    def test_service_and_transport_dont_consume_future_images(self):
        worker = Worker(15, {"all": cycle([50_000_000])}, 500)
        for t in (100, 150, 175, 200):
            worker.submit(t * 1_000_000, t, "drive")
        self.assertIsNone(worker.take(214_000_000))
        self.assertEqual(worker.take(215_000_000), (100_000_000, 100, 100_000_000))
        self.assertEqual(worker.take(315_000_000), (175_000_000, 175, 100_000_000))
        self.assertEqual(worker.take(415_000_000), (200_000_000, 200, 100_000_000))
        self.assertEqual(worker.dropped, 1)
        with self.assertRaises(ValueError):
            worker.submit(175_000_000, 175, "drive")

    def test_latest_result_and_malformed_work_rate(self):
        worker = Worker(5)
        worker.submit(100_000_000, 1, "align")
        worker.submit(110_000_000, 2, "align")
        self.assertEqual(worker.take(115_000_000)[1], 2)
        self.assertEqual(worker.dropped, 1)
        self.assertIsNone(worker.take(116_000_000))
        for rate in (0, math.inf, math.nan, -1):
            with self.assertRaises(ValueError):
                Worker(0, {}, rate)

    def test_partial_mission_never_claims_completion(self):
        partial = time_budget(44.2, flight_s=122.04)
        self.assertFalse(partial["all_times_supplied"])
        self.assertEqual(partial["remaining_s"], {"120": -46.24, "180": 13.76, "240": 73.76})
        self.assertEqual(
            time_budget(44.2, flight_s=122.04, other_s=73.8)["remaining_s"]["240"], -0.04
        )
        for bad in (-1, math.nan, math.inf):
            with self.assertRaises(ValueError):
                time_budget(10, other_s=bad)

    def test_support_rotation_without_cad(self):
        pad = survey()
        feet = np.array([[-0.1, 0.4], [-0.1, -0.4], [0.1, 0.0]])
        with patch("mission.supports", return_value=feet):
            self.assertAlmostEqual(support_gap(pad, [0, 0], 0), 0.8192)
            self.assertAlmostEqual(support_gap(pad, [1.2192, 0], 0), -0.1)
            self.assertAlmostEqual(support_gap(pad, [0, 1.0], 0), -0.1808)
            self.assertAlmostEqual(support_gap(pad, [0, 1.0], math.pi / 2), 0.1192)

    @unittest.skipUnless(
        (MODEL / "meshes/wrapped_frame.stl").is_file(), "Wrapped airframe mesh is local"
    )
    def test_fin_support_at_edge(self):
        pad = survey()
        self.assertGreater(support_gap(pad, [0, 0], 0), 0.8)
        self.assertLess(support_gap(pad, [1.2192, 0], 0), 0)
        self.assertLess(support_gap(pad, [0, 1.0], 0), 0)
        self.assertGreater(support_gap(pad, [0, 1.0], math.pi / 2), 0)


class CameraTests(unittest.TestCase):
    def test_measure_nonlevel_mount_from_known_stations(self):
        k = np.array([[666.0, 0, 400], [0, 661.0, 300], [0, 0, 1]])
        d = np.array([-0.12, 0.02, 0.001, -0.002, 0.0])
        yaw, pitch, roll = np.radians([7.5, -4, 2])
        offset = np.array([0.055, -0.011, 0.075])
        cam = FrontCamera(
            load_tag_map(PKG / "config/aircraft_apriltag_map.yaml"),
            offset,
            yaw_rad=yaw,
            pitch_rad=pitch,
            roll_rad=roll,
        )
        samples = []
        for pose in ((-0.28, 0.0, 0.0), (-0.75, -0.22, 0.3), (-1.0, 0.45, -0.4)):
            for tag_id in (20, 21, 22):
                samples.extend(board_points(cam, pose, tag_id))
        obj = np.array(samples)
        camera_to_rover = np.array([[0.0, 0.0, 1.0], [-1.0, 0.0, 0.0], [0.0, -1.0, 0.0]])
        orientation = cv2.Rodrigues(np.array([0.0, 0.0, yaw]))[0] @ camera_to_rover
        orientation = orientation @ cam.level_from_optical
        optical = (obj - offset) @ orientation
        uv = cv2.projectPoints(optical, np.zeros(3), np.zeros(3), k, d)[0].reshape(-1, 2)
        fit, _, _ = extrinsics(obj, uv, k, d)
        np.testing.assert_allclose(fit["camera_offset_m"], offset, atol=1e-7)
        for name, angle in zip(("yaw", "pitch", "roll"), (yaw, pitch, roll)):
            self.assertAlmostEqual(fit["camera_" + name + "_rad"], angle)
        with self.assertRaises(ValueError):
            extrinsics(obj[:4], uv[:4], k, d)

    def test_padded_image_and_pixel_coordinates(self):
        payload = bytes([30, 40, 0, 0, 50, 60, 0, 0])
        image = SimpleNamespace(width=2, height=2, step=4, encoding="mono8", data=payload)
        np.testing.assert_array_equal(image_view(image), [[30, 40], [50, 60]])
        for encoding in ("bgr8", "rgb8", "mono16"):
            image.encoding = encoding
            with self.assertRaises(ValueError):
                image_view(image)
        k = [540, 0, 640, 0, 540, 480, 0, 0, 1]
        self.assertEqual(band(960, k), (320, 640))
        with self.assertRaises(ValueError):
            band(960, [0] * 9)

        def fake(roi):
            self.assertEqual(roi.shape, (320, 1280))
            self.assertEqual(roi[0, 0], 10)
            return [
                SimpleNamespace(
                    tag_id=21,
                    tag_family=b"tag36h11",
                    hamming=0,
                    decision_margin=81,
                    corners=[[3, 4], [5, 4], [5, 8], [3, 8]],
                    center=[4, 6],
                    homography=np.eye(3),
                )
            ]

        img = np.zeros((960, 1280), np.uint8)
        img[320, 0] = 10
        (tag,) = detect(SimpleNamespace(detect=fake), img, k)
        self.assertEqual(tag.corners[0].y, 324)
        self.assertEqual(tag.center, (4, 326))
        self.assertEqual(tag.homography[5], 320)

    def test_offset_yaw_pitch_roll_and_visible_fin(self):
        k = np.array([[1000.0, 0, 640.0], [0, 1000.0, 480.0], [0, 0, 1.0]])
        pitch, roll, yaw = np.radians([4.0, -2.0, -6.0])
        cam = FrontCamera(
            load_tag_map(PKG / "config/aircraft_apriltag_map.yaml"),
            [0.058, -0.001, 0.063],
            yaw_rad=yaw,
            pitch_rad=pitch,
            roll_rad=roll,
        )
        xy = np.array([-0.92, -0.87])
        h = 0.7
        lens = np.r_[
            xy - SPAR_OFFSET + planar_rotation(h) @ [0.058, -0.001], cam.expected_z + 0.063
        ]
        tags = []
        for i in (20, 21, 22, 27):
            d = cam.all_points[i] - lens
            forward, left = (d[:, :2] @ planar_rotation(h + yaw)).T
            optical = np.column_stack([-left, -d[:, 2], forward])
            optical = (
                optical
                @ cv2.Rodrigues(np.array([pitch, 0.0, 0.0]))[0]
                @ cv2.Rodrigues(np.array([0.0, 0.0, roll]))[0]
            )
            uv = optical @ k.T
            tags.append(
                SimpleNamespace(
                    id=i,
                    family=cam.family,
                    hamming=0,
                    decision_margin=50.0,
                    corners=[SimpleNamespace(x=x / z, y=y / z) for x, y, z in uv],
                )
            )
        for base, heading, ids in (
            cam.pose(tags, k.ravel(), []),
            capture_pose(cam, tags, k.ravel(), [], xy + [0.001, -0.001], h + 0.004, delivery=True),
        ):
            self.assertEqual(ids, [20, 21, 22, 27])
            np.testing.assert_allclose(base[:2] + SPAR_OFFSET, xy, atol=0.001)
            self.assertAlmostEqual(heading, h, places=3)
        bad = tags[-1]
        bad.id = 26
        with self.assertRaises(ValueError):
            capture_pose(cam, [bad], k.ravel(), [], xy, h, delivery=True)


class TrackingTests(ControllerTest):
    def launch(self, xy=(0, 0), yaw=0, peer=None, gap=PARK_GAP):
        return Parking(
            self.lib,
            survey(),
            Delivery(0, [0, 0, 0], MOUNT),
            aircraft(xy, yaw),
            DOCK,
            peer=peer,
            simulation=True,
            calibration=Calibration(standard_lens=True, fallback_gap_m=gap),
        )

    def test_requires_fresh_spar_to_start(self):
        for ids, age in (
            ([20], 0),
            ([26], 0),
            ([20, 22], 0),
            ([21, 21], 0),
            ([21], 0.16),
            ([21], -0.1),
        ):
            p = self.launch()
            observation = 123, np.r_[p.xy - SPAR_OFFSET, -0.06], 0, ids
            self.assertEqual(p.step(1, [0, 0], 0, aircraft([0, 0]), observation, age), (0, 0))
            self.assertIsNone(p.fix)

    def test_single_marker_tracks_but_never_saves(self):
        p = self.launch()
        xy = p.xy.copy()
        for i in range(2):
            t = 1 + i * 0.1
            observation = 123, np.r_[xy - SPAR_OFFSET, -0.06], 0, [21]
            left, right = p.step(t, [0, 0], 0, aircraft([0, 0], now=t), observation)
            self.assertLess(max(left, right), 0)
            self.assertEqual(bool(p.fix), i == 0)
            self.assertEqual(len(p.delivery.samples), 0)
        with self.assertRaises(ValueError):
            p.save(t, self.folder.name)
        for i in range(13):
            t = 1.2 + 0.1 * i
            cmd = p.step(t, [0, 0], 0, aircraft([0, 0], now=t), None)
        self.assertEqual(cmd, (0, 0))
        self.assertEqual(p.phase, "hold")
        self.assertEqual(
            p.step(t + 0.1, [0, 0], 0, aircraft([0, 0], now=t + 0.1), observation), (0, 0)
        )

    def test_no_marker_no_blind_motion(self):
        p = self.launch()
        for i in range(22):
            t = 1 + i / 10
            self.assertEqual(p.step(t, [0, 0], 0, aircraft([0, 0], now=t), None), (0, 0))
        self.assertIn("view", p.reason)

    def test_rejects_bad_motion_and_loss_of_plane(self):
        for ticks, gyro, center in (
            ([10000, 0], 0, [0, 0]),
            ([0, 0], math.nan, [0, 0]),
            ([0, 0], 0, [0.04, 0]),
        ):
            p = self.launch()
            p.step(1, [0, 0], 0, aircraft([0, 0]), (1, np.r_[p.xy - SPAR_OFFSET, -0.06], 0, [21]))
            self.assertEqual(p.step(1.1, ticks, gyro, aircraft(center, now=1.1), None), (0, 0))
            self.assertEqual(p.phase, "hold")

    def test_fallback_is_opt_in_and_keeps_capture_corridor(self):
        peer = record(survey(), [0.9144, 0.9144], -3 * math.pi / 4)
        args = ([-0.0361971, 0.113246], math.radians(-73.17879), peer)
        with self.assertRaisesRegex(ValueError, "No perimeter"):
            self.launch(*args)
        p = self.launch(*args, gap=0.65)
        self.assertEqual(p.park_gap_m, 0.65)
        self.assertGreater(airframe_gap(p.target), 0.68)
        self.assertGreater(p.landing.edge_gap(p.target), 0.18)
        self.assertGreater(np.linalg.norm(p.landing.enu(p.target)), 1.0)
        with self.assertRaises(ValueError):
            self.launch(*args, gap=0.1)
        self.assertEqual(self.launch(gap=0.65).park_gap_m, PARK_GAP)


if __name__ == "__main__":
    unittest.main()
