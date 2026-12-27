import unittest
from pathlib import Path

import cv2

ROOT = Path(__file__).resolve().parents[1]


class AircraftDetection(unittest.TestCase):
    def test_camera_views(self):
        detector = cv2.aruco.ArucoDetector(
            cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
        )
        for view, expected in (
            ("dock-mounted", [20, 21, 22]),
            ("dock-gear", [23, 24, 25]),
            ("wrapped-front", [20, 21, 22]),
            ("wrapped-back", [23, 24, 25]),
            ("wrapped-left", [26]),
            ("wrapped-right", [27]),
            ("wrapped-finleft", [26]),
            ("wrapped-finright", [27]),
            ("wrapped-center", [21]),
            ("wrapped-close", [20]),
            ("wrapped-angle", [21, 22, 27]),
        ):
            with self.subTest(view=view):
                path = ROOT / "records/assets" / f"{view}.png"
                image = cv2.imread(str(path), cv2.IMREAD_GRAYSCALE)
                self.assertIsNotNone(image)
                corners, ids, _ = detector.detectMarkers(image)
                self.assertIsNotNone(ids)
                centers = [points[0, :, 0].mean() for points in corners]
                self.assertEqual([int(i) for _, i in sorted(zip(centers, ids.flat))], expected)
                for tag_id in expected:
                    texture = ROOT / f"gz-models/models/AprilTag36h11/tag36h11_{tag_id:05d}.png"
                    original = cv2.imread(str(texture), cv2.IMREAD_GRAYSCALE)
                    self.assertIsNotNone(original)
                    _, source_ids, _ = detector.detectMarkers(original)
                    self.assertIsNotNone(source_ids)
                    self.assertEqual(source_ids.flatten().tolist(), [tag_id])


if __name__ == "__main__":
    unittest.main()
