import unittest
from pathlib import Path

import cv2

ROOT = Path(__file__).resolve().parents[1]


class AircraftDetection(unittest.TestCase):
    def test_rover_camera_views(self):
        detector = cv2.aruco.ArucoDetector(
            cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
        )
        for view, expected in (
            ("front", [24, 20, 25]),
            ("back", [27, 21, 26]),
            ("left", [22]),
            ("right", [23]),
            ("finleft", [22]),
            ("finright", [23]),
            ("center", [20]),
        ):
            with self.subTest(view=view):
                path = ROOT / "records/assets" / f"wrapped-{view}.png"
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
