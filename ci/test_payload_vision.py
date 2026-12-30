"""Camera geometry, timing and Pi-side delivery checks with no ROS or Gazebo."""

import math
import sys
import unittest
from io import StringIO
from itertools import cycle
from types import SimpleNamespace
from unittest.mock import patch

import cv2
import numpy as np
from test_payload_capture import DOCK, follow, record
from test_payload_parking import MOUNT, PKG, ROOT, ControllerTest, aircraft, survey

sys.path.insert(0, str(ROOT / "analysis/delivery-replay"))

# isort: split
from landing_lab import samples
from mission import MODEL, support_gap, time_budget
from mount import board_points, extrinsics
from payload.capture import capture_pose
from payload.delivery import Delivery, FrontCamera
from payload.dlz import EDGE_RESERVE, PARK_GAP, SPAR_OFFSET, airframe_gap, planar_rotation
from payload.pilot import Calibration, Parking
from payload.tag_image import band, detect, image_view
from payload.tag_map import load_tag_map
from worker import Worker


class TimingTests(unittest.TestCase):
    def test_exchange_replay_requires_two_separate_stopped_drives(self):
        trial = {"landing_enu_deg": [0, 0, 0], "target_enu_m": [0.9, 0.9]}
        legs = {name: {"elapsed_s": 0.2, "goal_error_mm": 0} for name in ("delivery", "capture")}

        def replay(start=300_000_000, left=0, right=0):
            data = (
                "leg,tick_ns,left_rad_s,right_rad_s,east_m,north_m,estimate_x,estimate_y,"
                "yaw_error_deg,phase,tags,accepted\n"
                "delivery,100000000,-1,-1,-0.28,0,-0.28,0,0,reverse,[21],True\n"
                f"delivery,200000000,{left},0,0.9,0.9,0.9,0.9,0,ready,[21],True\n"
                f"capture,{start},1,1,-0.9,0.9,-0.9,0.9,0,transit,[20],True\n"
                f"capture,{start + 100_000_000},0,{right},-0.28,0,-0.28,0,0,ready,[21],True\n"
            )
            with patch("pathlib.Path.open", return_value=StringIO(data)):
                return samples(ROOT, trial, legs)

        # A and B use the same dock at different times.
        path = replay()
        self.assertEqual(path[0][:2], path[-1][:2])
        for start in (100_000_000, 200_000_000):
            with self.assertRaisesRegex(ValueError, "Overlapping"):
                replay(start=start)
        for wheels in ({"left": 1}, {"right": -1}):
            with self.assertRaisesRegex(ValueError, "Missing final wheel stop"):
                replay(**wheels)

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

    def test_full_frame_retry_only_recovers_large_clipped_fins(self):
        image = np.zeros((960, 1280, 3), np.uint8)
        k = [540, 0, 640, 0, 540, 480, 0, 0, 1]
        image[40, 70, :] = 121
        observations = []

        def candidate(tag=26, top=140, width=48, hamming=0, margin=48):
            xy = np.array([[0, 0], [1, 0], [1, 1], [0, 1]]) * width + [300, top]
            return SimpleNamespace(
                tag_id=tag,
                tag_family=b"tag36h11",
                hamming=hamming,
                decision_margin=margin,
                corners=xy,
                center=xy.mean(axis=0),
                homography=np.eye(3),
            )

        def fake(gray):
            observations.append(gray.shape)
            if len(observations) == 1:
                return []
            self.assertEqual(gray[20, 35], 121)
            return [
                candidate(),
                candidate(tag=21),
                candidate(top=172),
                candidate(width=30),
                candidate(hamming=1),
                candidate(margin=29),
            ]

        (tag,) = detect(SimpleNamespace(detect=fake), image, k, bgr=True)
        self.assertEqual(observations, [(320, 1280), (480, 640)])
        self.assertEqual(tag.id, 26)
        self.assertEqual(tag.center, (648, 328))
        self.assertEqual((tag.corners[0].x, tag.corners[0].y), (600, 280))
        np.testing.assert_array_equal(tag.homography, np.diag([2, 2, 1]).ravel())

        # Do not spend another decode on an already full-frame image.
        observations.clear()
        self.assertEqual(list(detect(SimpleNamespace(detect=fake), image)), [])
        self.assertEqual(observations, [(960, 1280)])

    def test_recover_edge_on_spar_beside_a_single_fin(self):
        # The detector sees the front of the spar narrowest when a fin is
        # prominent. Recover calibrated coordinates, including the crop.
        image = np.zeros((450, 800), np.uint8)
        k = [620, 0, 400, 0, 620, 225, 0, 0, 1]
        top = band(450, k)[0]

        def marker(tag, width, height, center, errors=0):
            corners = np.array([[-1, -1], [1, -1], [1, 1], [-1, 1]]) * [width / 2, height / 2]
            return SimpleNamespace(
                tag_id=tag,
                tag_family=b"tag36h11",
                hamming=errors,
                decision_margin=42,
                corners=corners + center,
                center=np.asarray(center),
                homography=np.eye(3),
            )

        for side, left in [(26, 312), (27, 88)]:
            fin = marker(side, 38, 45, [300, 190])
            spar = marker(21, 24, 36, [160, 62])

            def recovered(tags):
                frames = iter([[fin], tags])

                def fake(patch):
                    matches = next(frames)
                    if matches is tags:
                        self.assertEqual(patch.shape, (144, 400))
                    return matches

                return list(detect(SimpleNamespace(detect=fake), image, k))

            a, b = recovered([spar])
            self.assertEqual((a.id, b.id), (side, 21))
            self.assertEqual(b.center, (left + 80, top + 168))
            self.assertEqual((b.corners[0].x, b.corners[0].y), (left + 74, top + 150))
            np.testing.assert_array_equal(b.homography, [0.5, 0, left, 0, 1, top + 106, 0, 0, 1])
            # No duplicate ID, bit correction or unresolved sliver may
            # supply the second print needed by parking verification.
            for tags in (
                [fin],
                [spar, spar],
                [marker(21, 24, 36, [160, 62], 1)],
                [marker(21, 18, 36, [160, 62])],
            ):
                self.assertEqual([t.id for t in recovered(tags)], [side])

    def test_small_tag_retry_is_a_single_consistent_read(self):
        image = np.zeros((960, 1280), np.uint8)
        k = [500, 0, 640, 0, 500, 480, 0, 0, 1]
        xy = np.array([[95, 95], [105, 95], [105, 105], [95, 105]], dtype=float)
        original = SimpleNamespace(
            tag_id=21,
            tag_family=b"tag36h11",
            hamming=1,
            decision_margin=39,
            corners=xy,
            center=np.array([100, 100]),
            homography=np.eye(3),
        )
        retry = dict(
            tag_id=21,
            tag_family=b"tag36h11",
            hamming=0,
            decision_margin=41,
            corners=2 * (xy - 64),
            center=np.array([72, 72]),
            homography=np.eye(3),
        )
        for change in (
            {},
            {"tag_id": 20},
            {"tag_family": b"other"},
            {"hamming": 1},
            {"decision_margin": 29},
            {"corners": retry["corners"] + 8},
        ):

            def fake(img):
                if img.shape == (320, 1280):
                    return [original]
                self.assertEqual(img.shape, (144, 144))
                return [SimpleNamespace(**(retry | change))]

            (tag,) = detect(SimpleNamespace(detect=fake), image, k)
            self.assertEqual(tag.hamming, int(bool(change)))
            self.assertEqual(tag.id, 21)
            self.assertEqual(tag.center, (100, 420))
            self.assertEqual((tag.corners[0].x, tag.corners[0].y), (95, 415))
            if not change:
                np.testing.assert_allclose(tag.homography, [0.5, 0, 64, 0, 0.5, 384, 0, 0, 1])

        calls = []

        def many(img):
            calls.append(img.shape)
            return [original] * 5 if len(calls) == 1 else []

        self.assertEqual(len(list(detect(SimpleNamespace(detect=many), image, k))), 5)
        self.assertEqual(len(calls), 4)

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

    def borderline_stop(self):
        p = self.launch()
        p.phase = "settle"
        p.tracker.first_fix = True
        p.park_gap_m = 0.65
        p.target = np.array([-0.93, 0.0])
        p.xy = np.array([-0.898, 0.0])
        p.yaw = 0
        return p

    def test_biased_parking_range_gets_one_measured_correction(self):
        for fault in ("none", "lost", "stalled", "turned", "blocked"):
            with self.subTest(fault=fault):
                p = self.borderline_stop()
                if fault == "blocked":
                    p.peer = p.xy - [0.29, 0]
                radius, _, _, ticks = p.calibration.geometry
                count = 0
                cmd = (0, 0)
                last_motion = None
                for i in range(45):
                    now = 1 + 0.1 * i
                    if cmd[0] and fault != "stalled":
                        count += round(cmd[0] * 0.1 * ticks / math.tau)
                        last_motion = now
                    xy = np.array([-0.898 + count * math.tau * radius / ticks, 0])
                    pair = (round(now * 1e9), np.r_[xy - SPAR_OFFSET, -0.06], 0, [20, 21])
                    if p.tracker.trimmed and fault == "lost":
                        pair = None
                    gyro = 1.9 if p.tracker.trimmed and fault == "turned" else 0
                    cmd = p.step(now, [count, count], gyro, aircraft([0, 0], now=now), pair)
                    if cmd != (0, 0):
                        self.assertGreaterEqual(i, 9)
                        self.assertEqual(cmd[0], cmd[1])
                        self.assertLess(cmd[0], 0)
                        self.assertFalse(p.delivery.samples)
                        self.assertFalse(p.ready)
                    if p.phase in ("hold", "ready"):
                        break
                self.assertEqual(cmd, (0, 0))
                self.assertEqual(p.tracker.trimmed, fault != "blocked")
                if fault == "none":
                    self.assertTrue(p.ready, p.reason)
                    self.assertAlmostEqual(p.xy[0], p.target[0], delta=0.003)
                    self.assertGreaterEqual(now - last_motion, 0.85)
                    self.assertGreater(p.delivery.samples[0][1], last_motion)
                    p.record(now)
                else:
                    self.assertEqual(p.phase, "hold")
                    with self.assertRaises(ValueError):
                        p.record(now)

    def test_stop_turning_on_a_pair_and_resume_if_lost(self):
        p = self.borderline_stop()
        p.xy = p.target.copy()
        p.yaw = 0.15
        t = p.tracker
        t.view_offset = 0.34
        t.last_fix = t.last_pair = 1.0
        self.assertEqual(t.parking_view(p, 1.1, 0.0), 0.0)
        t.last_fix = 1.3
        self.assertAlmostEqual(t.parking_view(p, 1.3, 0.0), 0.19)

    def test_brake_before_swinging_toward_a_neighbor(self):
        p = self.borderline_stop()
        p.xy = p.target.copy()
        p.yaw = 0.35
        t = p.tracker
        t.last_fix = t.last_pair = 1.0
        p.peer = p.xy + [0.0, 0.34]
        self.assertEqual(t.parking_view(p, 1.1, 0.0), 0.0)
        self.assertFalse(p.ready)
        # A turn away from the neighbor is still useful. Losing the
        # pair also permits the normal search to continue.
        p.peer = p.xy - [0.0, 0.34]
        self.assertAlmostEqual(t.parking_view(p, 1.1, 0.0), -0.35)
        p.peer = p.xy + [0.0, 0.34]
        t.last_fix = 1.3
        self.assertAlmostEqual(t.parking_view(p, 1.3, 0.0), -0.35)

    def test_stop_reverse_coast_before_scanning_beside_waiting_rover(self):
        p = self.launch()
        p.phase = "drive"
        p.xy = np.array([-0.55, 0.10])
        p.yaw = 0.0
        p.peer = p.xy + [-0.31, 0.0]
        t = p.tracker
        t.dt = 0.1
        t.command = (-5.0, -5.0)
        # A lost wing requests an in-place turn. With the waiting rover
        # behind us both wheels should brake at the normal ramp rate.
        left, right = t.drive(p, 0.0, 1.1)
        self.assertAlmostEqual(left, -3.8)
        self.assertAlmostEqual(right, -3.8)
        for _ in range(5):
            left, right = t.drive(p, 0.0, 1.1)
        self.assertLess(left, 0)
        self.assertAlmostEqual(left, -right)
        # Once alongside the other rover, or moving away from it,
        # keep the turn instead of repeatedly stopping in the passage.
        for peer_offset in ([0.31, 0.0], [-0.05, -0.31]):
            with self.subTest(peer=peer_offset):
                p.peer = p.xy + peer_offset
                t.command = (-5.0, -5.0)
                left, right = t.drive(p, 0.0, 1.1)
                self.assertLess(left, right)

    def test_adjustment_requires_agreement_and_never_repeats(self):
        p = self.borderline_stop()
        self.assertAlmostEqual(p.tracker.adjustment_distance(p, p.xy), 0.032)
        self.assertEqual(p.tracker.adjustment_distance(p, p.target), 0)
        p.tracker.trimmed = True
        self.assertEqual(p.tracker.adjustment_distance(p, p.xy), 0)

    def test_shorter_correction_preserves_coasting_room(self):
        p = self.borderline_stop()
        # Place the same marginal stop against the physical drive limit.
        p.landing = self.launch(xy=(-0.162, 0), gap=0.12).landing
        travel = p.tracker.adjustment_distance(p, p.xy)
        self.assertAlmostEqual(travel, 0.026)
        self.assertFalse(p.tracker.clear(p, p.xy - [0.032 + 0.008, 0]))
        self.assertTrue(p.tracker.clear(p, p.xy - [travel + 0.008, 0]))
        # Every shorter step still needs permission from both measurements.
        self.assertEqual(p.tracker.adjustment_distance(p, p.target), 0.0)
        p.peer = p.xy - [0.29, 0]
        self.assertEqual(p.tracker.adjustment_distance(p, p.xy), 0.0)

    def test_close_spar_can_restore_a_view_but_never_certify_a_stop(self):
        for case in ("pair", "occluded", "lost", "unstable", "wing"):
            with self.subTest(case=case):
                p = self.launch()
                p.phase = "settle"
                p.tracker.first_fix = True
                p.park_gap_m = 0.12
                start = np.array([-0.365, 0.146])
                p.xy = start.copy()
                p.target = np.array([-0.396, 0.20553])
                heading = math.atan2(-start[1], -start[0])
                p.yaw = heading
                radius, _, _, ticks = p.calibration.geometry
                count = 0
                cmd = (0, 0)
                last_motion = None
                for i in range(45):
                    now = 1 + 0.1 * i
                    if cmd[0] < 0 and cmd[0] == cmd[1]:
                        count += round(cmd[0] * 0.1 * ticks / math.tau)
                        last_motion = now
                    xy = start + np.array([math.cos(heading), math.sin(heading)]) * (
                        count * math.tau * radius / ticks
                    )
                    if case == "unstable":
                        xy[1] += 0.009 * (-1) ** i
                    ids = [22] if case == "wing" else [21]
                    if case == "pair" and p.tracker.trimmed and p.tracker.trim is None:
                        ids.append(22)
                    vision = (round(now * 1e9), np.r_[xy - SPAR_OFFSET, -0.06], heading, ids)
                    if case == "lost" and p.tracker.trimmed:
                        vision = None
                    cmd = p.step(now, [count, count], 0, aircraft([0, 0], now=now), vision)
                    if cmd[0] == cmd[1] and cmd[0]:
                        self.assertGreaterEqual(i, 10)
                        self.assertLess(cmd[0], 0)
                        self.assertFalse(p.delivery.samples)
                    if p.phase in ("hold", "ready") or (case == "occluded" and cmd[0] != cmd[1]):
                        break
                self.assertEqual(p.tracker.trimmed, case not in ("unstable", "wing"))
                if case == "pair":
                    self.assertTrue(p.ready, p.reason)
                    self.assertGreaterEqual(now - last_motion, 0.85)
                    self.assertGreater(p.delivery.samples[0][1], last_motion)
                    p.record(now)
                else:
                    if case == "lost":
                        self.assertEqual(p.phase, "hold")
                    if case == "occluded":
                        self.assertNotEqual(cmd[0], cmd[1])
                    self.assertIsNone(p.tracker.last_pair)
                    self.assertFalse(p.ready)
                    with self.assertRaises(ValueError):
                        p.record(now)

    def test_one_disputed_stop_needs_a_new_stationary_window(self):
        # The last pair lands just outside the 75 mm stop tolerance
        # while the filtered pose and all earlier fixes still agree.
        for after in ("fresh", "bad", "lost", "moving"):
            with self.subTest(after=after):
                p = self.launch(gap=0.65)
                inward = -p.target / np.linalg.norm(p.target)
                p.xy = p.target + 0.058 * inward
                p.yaw = math.atan2(*inward[::-1])
                p.phase = "settle"
                p.tracker.first_fix = True
                for i in range(30):
                    now = 1 + i / 10
                    retry = p.tracker.recheck_since is not None
                    miss = i == 10 or (retry and after == "bad")
                    xy = p.target + (0.078 if miss else 0.058) * inward
                    pair = (round(now * 1e9), np.r_[xy - SPAR_OFFSET, -0.06], p.yaw, [20, 21])
                    if retry and after == "lost":
                        pair = None
                    gyro = 0.08 if retry and after == "moving" else 0
                    cmd = p.step(now, [0, 0], gyro, aircraft([0, 0], now=now), pair)
                    self.assertEqual(cmd, (0, 0))
                    if i == 10:
                        self.assertEqual(p.phase, "settle")
                        self.assertEqual(p.tracker.recheck_since, now)
                        self.assertEqual(len(p.delivery.samples), 0)
                    if p.phase in ("hold", "ready"):
                        break
                if after == "fresh":
                    self.assertTrue(p.ready, p.reason)
                    self.assertGreaterEqual(now - p.tracker.recheck_since, 0.85)
                    self.assertGreater(p.delivery.samples[0][0], 2_000_000_000)
                    p.record(now)
                else:
                    self.assertEqual(p.phase, "hold")
                    with self.assertRaises(ValueError):
                        p.record(now)

    def test_fin_tracks_only_on_its_own_side_after_release(self):
        p = self.launch()
        # A far fin can constrain heading along an oblique reverse. It
        # cannot supply range, start the reverse or save a parking fix.
        p.xy = np.array([-0.70, -0.98])
        p.yaw = 1.0
        p.phase = "drive"
        xyz = np.r_[p.xy + (0.02, 0) - SPAR_OFFSET, -0.06]
        plane = aircraft([0, 0])
        p.tracker.correct(p, 1, plane, (1, xyz, 1.02, [27]), 0.0)
        self.assertIsNone(p.tracker.last_fix)
        p.tracker.first_fix = True
        p.tracker.correct(p, 1.1, plane, (2, xyz, 1.02, [26]), 0.0)
        self.assertIsNone(p.tracker.last_fix)
        before = p.xy.copy()
        p.tracker.correct(p, 1.2, plane, (3, xyz, 1.02, [27]), 0.0)
        self.assertEqual(p.tracker.last_fix, 1.2)
        self.assertGreater(p.yaw, 1.0)
        np.testing.assert_array_equal(p.xy, before)
        self.assertFalse(p.delivery.samples)
        with self.assertRaises(ValueError):
            p.record(1.2)

    def test_single_distant_wing_does_not_pull_the_estimate_sideways(self):
        center = (0.5, 0)
        p = self.launch(center)
        p.xy = np.array([-1.20, -0.30])
        p.yaw = -0.3
        p.phase = "drive"
        p.tracker.first_fix = True
        plane = aircraft(center)
        before = p.xy.copy()
        for j in range(1, 21):
            xyz = np.r_[p.xy + (0.0, 0.035) - SPAR_OFFSET, -0.0644]
            p.tracker.correct(p, j / 10, plane, (round(j * 1e8), xyz, -0.28, [22]), 0.05)
        self.assertGreater(p.yaw, -0.3)
        np.testing.assert_array_equal(p.xy, before)
        self.assertIsNone(p.tracker.last_pair)
        self.assertFalse(p.delivery.samples)
        xyz = np.r_[before + (0.0, 0.035) - SPAR_OFFSET, -0.0644]
        p.tracker.correct(p, 2.1, plane, (2_050_000_000, xyz, -0.28, [21, 22]), 0.05)
        self.assertGreater(p.xy[1], before[1])
        self.assertIsNotNone(p.tracker.last_pair)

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

    def test_configured_floor_keeps_capture_corridor(self):
        peer = record(survey(), [0.9144, 0.9144], -3 * math.pi / 4)
        args = ([-0.0361971, 0.113246], math.radians(-73.17879), peer)
        wide = self.launch(*args)
        self.assertGreaterEqual(wide.park_gap_m, PARK_GAP)
        follow(self, wide, args[0], args[1], actual_peer=wide.peer)
        self.assertTrue(wide.ready, wide.reason)
        p = self.launch(*args, gap=0.65)
        self.assertEqual(p.park_gap_m, 0.65)
        self.assertGreater(airframe_gap(p.target), 0.68)
        self.assertGreater(p.landing.edge_gap(p.target), 0.18)
        self.assertGreater(np.linalg.norm(p.landing.enu(p.target)), 1.0)
        with self.assertRaises(ValueError):
            self.launch(*args, gap=0.1)
        self.assertEqual(self.launch(gap=0.65).park_gap_m, 0.65)
        self.assertEqual(self.launch(gap=PARK_GAP).park_gap_m, PARK_GAP)

    def test_tight_perimeter_is_last_resort(self):
        peer = record(survey(), [0.9144, 0.9144], -3 * math.pi / 4)
        # The extra outer stop can preserve the requested gap at this heading.
        wide = self.launch([0.2, 0.2], math.radians(-114.13), peer, gap=0.65)
        self.assertGreaterEqual(airframe_gap(wide.target), 0.68)
        self.assertGreaterEqual(wide.park_gap_m, 0.65)

        args = ([0.20, 0.20], math.radians(-116), peer)
        farther = self.launch(*args, gap=0.65)
        self.assertGreaterEqual(farther.park_gap_m, 0.65)
        follow(self, farther, args[0], args[1], actual_peer=farther.peer)
        self.assertTrue(farther.ready, farther.reason)
        p = self.launch(*args, gap=Calibration().fallback_gap_m)
        # With room around the fin, the default can reach the same
        # corner even though the configured minimum is smaller.
        np.testing.assert_allclose(p.target, farther.target, atol=1e-4)
        self.assertGreaterEqual(airframe_gap(p.target), 0.68)
        self.assertGreater(p.landing.edge_gap(p.target), 0.18)

    def test_close_stop_turns_for_a_second_tag_before_saving(self):
        # North-facing departures can reach a corner on a single arc.
        for north in (0.53, 0.54, 0.56):
            wide = self.launch((0, north), -math.pi / 2, gap=0.35)
            self.assertGreaterEqual(airframe_gap(wide.target), 0.38)
            follow(self, wide, (0, north), -math.pi / 2)
            self.assertTrue(wide.ready, wide.reason)
        self.assertGreater(np.min(np.abs(wide.landing.enu(wide.target))), 0.85)

        # The band makes a wider stop possible on the same landing.
        center, yaw = (-0.32827869, 0.6852252), -1.07701613
        wide = self.launch(center, yaw, gap=0.35)
        self.assertGreaterEqual(wide.park_gap_m, 0.35)
        path, _ = follow(self, wide, center, yaw)
        self.assertTrue(wide.ready, wide.reason)
        self.assertLess(min(wide.landing.edge_gap(xy) for _, xy, _ in path), EDGE_RESERVE)

        def narrow_view(_pilot, vision):
            angle = vision[2]
            return (*vision[:3], [21] if abs(angle) < 0.21 else [21, 22 if angle < 0 else 20])

        p = self.launch(center, yaw, gap=Calibration().fallback_gap_m)
        self.assertEqual(p.park_gap_m, EDGE_RESERVE)
        path, now = follow(self, p, center, yaw, glitch=narrow_view)
        self.assertTrue(p.ready, p.reason)
        self.assertGreater(abs(path[-1][2]), 0.21)
        self.assertGreaterEqual(airframe_gap(path[-1][1]), EDGE_RESERVE)
        self.assertEqual(len(p.record(now)["tag_ids"]), 2)

        single = self.launch(center, yaw, gap=Calibration().fallback_gap_m)
        _, now = follow(self, single, center, yaw, glitch=lambda _, v: (*v[:3], [21]))
        self.assertEqual(single.phase, "hold")
        with self.assertRaises(ValueError):
            single.record(now)


if __name__ == "__main__":
    unittest.main()
