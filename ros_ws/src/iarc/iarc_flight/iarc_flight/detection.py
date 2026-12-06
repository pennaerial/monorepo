"""Small colour/contrast detector for the solid-green IARC simulation only."""

import numpy as np

from iarc_flight.minemap import PixelDetection


class SimMineDetector:
    """Find compact dark, muted-green blobs against the brighter green ground.

    Thresholds are deliberately specific to the simulator materials. Shadows of
    the ground retain its saturation; mines are both darker and less saturated.
    No simulator positions or model names are used.
    """

    name = "sim_green_blobs"
    available = True

    def __init__(self):
        """Import OpenCV inside the detector worker, away from the flight loop."""
        import cv2

        self.cv = cv2
        cv2.setNumThreads(1)

    def detect(self, image, context) -> list[PixelDetection]:
        """Decode a ROS colour image (including row padding), then find centres."""
        channels = {"rgb8": 3, "bgr8": 3, "rgba8": 4, "bgra8": 4}.get(image.encoding)
        if channels is None:
            raise ValueError(f"Unsupported simulation image encoding: {image.encoding}")
        if image.step < image.width * channels or len(image.data) != image.height * image.step:
            raise ValueError("Invalid image row stride or data length")
        rows = np.frombuffer(image.data, dtype=np.uint8).reshape(image.height, image.step)
        pixels = rows[:, : image.width * channels].reshape(image.height, image.width, channels)
        rgb = pixels[:, :, :3]
        if image.encoding.startswith("bgr"):
            rgb = rgb[:, :, ::-1]
        hsv = self.cv.cvtColor(rgb, self.cv.COLOR_RGB2HSV)
        hue, saturation, value = self.cv.split(hsv)
        green = (hue >= 35) & (hue <= 95) & (saturation >= 20) & (value >= 15)
        # Subsample only the background statistics, never the mine mask.
        sample = hsv[::8, ::8][green[::8, ::8]]
        if len(sample) < 16:
            return []
        background_s, background_v = np.median(sample[:, 1:], axis=0)
        mask = (green & (value < 0.88 * background_v) & (saturation < 0.85 * background_s)).astype(
            np.uint8
        )
        count, labels, stats, centres = self.cv.connectedComponentsWithStats(mask, 8)
        detections = []
        for index in range(1, count):
            x, y, width, height, area = stats[index]
            # Reject speckles, large shadows and partially clipped objects.
            if not 6 <= area <= image.width * image.height * 0.002:
                continue
            if x < 2 or y < 2 or x + width > image.width - 2 or y + height > image.height - 2:
                continue
            if max(width, height) > 5 * min(width, height):
                continue
            component = labels[y : y + height, x : x + width] == index
            darkness = 1 - np.mean(value[y : y + height, x : x + width][component]) / background_v
            u, v = centres[index]
            detections.append(PixelDetection(float(u), float(v), float(np.clip(darkness, 0, 1))))
        return detections
