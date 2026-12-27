"""Camera and coordinate tests that run without a flight controller or ROS."""

import json
import math
import sys
import tempfile
import unittest
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
PACKAGE = ROOT / "ros_ws/src/sae/payload"
sys.path.insert(0, str(PACKAGE))

from payload.delivery import Aircraft, Delivery, FrontCamera  # noqa: E402
from payload.tag_map import load_tag_map  # noqa: E402

S = math.sqrt(0.5)
NOSE_UP = Aircraft(40.0, -75.0, 6, 900_000, 910_000, (S, 0, S, 0))
# Example mounting with aircraft forward = map Z, right = -Y, down = X.
MOUNT = (S, 0, S, 0)


def image_tags(name):
    detector = cv2.aruco.ArucoDetector(
        cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
    )
    image = cv2.imread(str(ROOT / f"records/assets/wrapped-{name}.png"), 0)
    corners, ids, _ = detector.detectMarkers(image)
    # These textures are rotated 180 degrees in OpenCV's convention. Convert to libapriltag.
    return [
        SimpleNamespace(
            id=int(i),
            family="tag36h11",
            hamming=0,
            decision_margin=100,
            corners=[SimpleNamespace(x=x, y=y) for x, y in c[0, [1, 0, 3, 2]]],
        )
        for i, c in zip(ids.flat, corners)
    ]


class CameraTest(unittest.TestCase):
    def setUp(self):
        self.camera = FrontCamera(
            load_tag_map(PACKAGE / "config/aircraft_apriltag_map.yaml"), [0.058, 0, 0.05]
        )
        f = 640 / math.tan(1.74 / 2)
        self.k = [f, 0, 640, 0, f, 480, 0, 0, 1]

    def test_rendered_camera_poses(self):
        for view, x, y, expected in [
            ("front", 0, 0, [20, 21, 22]),
            ("angle", 0.4, -0.65, [21, 22, 27]),
        ]:
            with self.subTest(view=view):
                position, ids = self.camera.locate(image_tags(view), self.k, [])
                self.assertEqual(ids, expected)
                np.testing.assert_allclose(position[:2], [x - 0.846251991, y], atol=0.025)

    def test_fin_can_support_but_cannot_replace_dock_face(self):
        tags = [t for t in image_tags("angle") if t.id in (21, 27)]
        position, ids = self.camera.locate(tags, self.k, [])
        self.assertEqual(ids, [21, 27])
        np.testing.assert_allclose(position[:2], [-0.446251991, -0.65], atol=0.025)
        with self.assertRaisesRegex(ValueError, "dock face"):
            self.camera.locate(image_tags("finleft") + image_tags("finright"), self.k, [])

    def test_incomplete_or_inconsistent_views(self):
        for view in ("back", "center", "finleft"):
            with self.assertRaises(ValueError):
                self.camera.locate(image_tags(view), self.k, [])
        tags = image_tags("front")
        tags[0].corners[0].x += 40
        with self.assertRaises(ValueError):
            self.camera.locate(tags, self.k, [])
        tags[0].hamming = 1
        tags[1].decision_margin = 10
        with self.assertRaises(ValueError):
            self.camera.locate(tags, self.k, [])

    def test_wrong_height(self):
        self.camera.expected_z = 0.2
        with self.assertRaisesRegex(ValueError, "height"):
            self.camera.locate(image_tags("front"), self.k, [])


class DeliveryTest(unittest.TestCase):
    def setUp(self):
        self.delivery = Delivery(4, [-0.3, 0.1, -0.05], MOUNT)
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)

    def feed(self, i, x=-0.85):
        return self.delivery.observe(
            100_000_000 * (i + 1), i / 10, NOSE_UP, [x, 0.2, -0.06], [20, 21, 22]
        )

    def test_backing_and_atomic_save(self):
        first = self.feed(0, -0.45)
        for i in range(1, 7):
            last = self.feed(i)
        self.assertAlmostEqual(last["north_m"] - first["north_m"], -0.4)
        with self.assertRaisesRegex(ValueError, "moving"):
            self.delivery.park(0.6, self.temp.name)
        for i in range(7, 14):
            self.feed(i)
        path = self.delivery.park(1.3, self.temp.name)
        record = json.loads(path.read_text())
        self.assertEqual(record["payload_id"], 4)
        self.assertEqual(record["tag_ids"], [20, 21, 22])
        self.assertAlmostEqual(record["north_m"], -0.90)
        self.assertAlmostEqual(record["east_m"], -0.10)
        self.assertAlmostEqual(record["latitude_deg"], 40 - 0.90 / 111034.6, places=9)
        self.assertAlmostEqual(record["longitude_deg"], -75 - 0.10 / 85393.9, places=9)
        with self.assertRaisesRegex(ValueError, "Already"):
            self.delivery.park(1.4, self.temp.name)
        self.assertEqual(list(Path(self.temp.name).iterdir()), [path])

    def test_plane_rotated_after_landing(self):
        plane = replace(NOSE_UP, q_wxyz=(0.5, -0.5, 0.5, 0.5))
        fix = plane.coordinates([0.3, 0, 1])
        self.assertAlmostEqual(fix["east_m"], 1)
        self.assertAlmostEqual(fix["north_m"], 0)

    def test_bad_aircraft_pose(self):
        for change in [
            dict(fix_type=5),
            dict(latitude_deg=math.nan),
            dict(gps_us=1),
            dict(q_wxyz=(0, 0, 0, 0)),
        ]:
            with self.assertRaises(ValueError):
                replace(NOSE_UP, **change).coordinates([0, 0, 0])
        with self.assertRaises(ValueError):
            Delivery(0, [math.nan] * 3, MOUNT)

    def test_stale_duplicate_and_interrupted_data(self):
        for i in range(6):
            self.feed(i)
        with self.assertRaisesRegex(ValueError, "advance"):
            self.feed(5)
        with self.assertRaisesRegex(ValueError, "fresh"):
            self.delivery.park(1.2, self.temp.name)
        self.feed(12)
        with self.assertRaisesRegex(ValueError, "five"):
            self.delivery.park(1.2, self.temp.name)
        self.assertEqual(list(Path(self.temp.name).iterdir()), [])

    def test_retry_failed_write(self):
        for i in range(6):
            self.feed(i)
        file = Path(self.temp.name) / "file"
        file.touch()
        with self.assertRaises(OSError):
            self.delivery.park(0.5, file)
        self.assertTrue(self.delivery.park(0.5, self.temp.name).exists())


if __name__ == "__main__":
    unittest.main()
