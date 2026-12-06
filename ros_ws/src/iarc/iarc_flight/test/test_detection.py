import json
from types import SimpleNamespace

import numpy as np
import pytest
from iarc_flight.detection import SimMineDetector
from iarc_flight.minemap import FrameContext, MineMap
from iarc_flight.perception import DetectorWorker


def scene(encoding="rgb8"):
    rgb = np.full((240, 320, 3), [51, 115, 38], dtype=np.uint8)
    rgb[116:125, 152:168] = [61, 87, 59]  # A mine at survey resolution.
    rgb[40:49, 50:66] = [61, 87, 59]
    rgb[160:190, 200:240] = [26, 58, 19]  # A ground-coloured shadow.
    rgb[20:40, 200:240] = 255  # Arena markings.
    rgb[210, 100] = [61, 87, 59]  # One-pixel noise.
    rgb[0:8, 0:12] = [61, 87, 59]  # Clipped mine; seen on a later frame.
    pixels = rgb[:, :, ::-1] if encoding.startswith("bgr") else rgb
    if "a8" in encoding:
        pixels = np.dstack((pixels, np.full((240, 320), 255, dtype=np.uint8)))
    rows = np.pad(pixels.reshape(240, -1), ((0, 0), (0, 7)))
    image = SimpleNamespace(
        width=320, height=240, step=rows.shape[1], encoding=encoding, data=rows.tobytes()
    )
    context = FrameContext(
        1, (0, 0, -4), (1, 0, 0, 0), (135, 0, 160, 0, 135, 120, 0, 0, 1), 320, 240
    )
    return image, context


@pytest.mark.parametrize("encoding", ["rgb8", "bgr8", "rgba8", "bgra8"])
def test_mine_centres_exclude_shadows_markings_noise_and_clipped_blobs(encoding):
    image, context = scene(encoding)
    detections = SimMineDetector().detect(image, context)
    assert len(detections) == 2
    np.testing.assert_allclose([(d.u, d.v) for d in detections], [(57.5, 44), (159.5, 120)])
    assert all(0 < d.confidence <= 1 for d in detections)


def test_empty_field():
    image, context = scene()
    image.data = bytes([51, 115, 38]) * image.width * image.height
    image.step = image.width * 3
    assert SimMineDetector().detect(image, context) == []


@pytest.mark.parametrize("brightness", [0.5, 1.3])
def test_relative_colour_thresholds_follow_lighting(brightness):
    image, context = scene()
    rows = np.frombuffer(image.data, np.uint8)
    image.data = np.clip(rows * brightness, 0, 255).astype(np.uint8).tobytes()
    assert len(SimMineDetector().detect(image, context)) == 2


def test_unsupported_or_malformed_images_fail_explicitly():
    image, context = scene()
    image.encoding = "mono8"
    with pytest.raises(ValueError, match="encoding"):
        SimMineDetector().detect(image, context)
    image.encoding = "rgb8"
    image.data = image.data[:-1]
    with pytest.raises(ValueError, match="stride"):
        SimMineDetector().detect(image, context)


def test_real_worker_detections_project_fuse_and_export(tmp_path):
    import time

    image, context = scene()
    worker = DetectorWorker(SimMineDetector, 256)
    try:
        assert worker.submit(image, context)
        deadline = time.monotonic() + 10
        result = None
        while result is None and time.monotonic() < deadline:
            time.sleep(0.01)
            result = worker.poll()
        assert result is not None
        detections, truncated, error = result
        assert error is None and not truncated
        mine_map = MineMap()
        for _ in range(2):
            mine_map.start_frame(context, detections)
            while mine_map.pending:
                mine_map.update()
        path = tmp_path / "mine_map.json"
        mine_map.save(path, {"detector": SimMineDetector.name, "detection_available": True})
        data = json.loads(path.read_text())
        assert len(data["mines"]) == 2
        assert all(m["observations"] == 2 and m["position"][2] == 0 for m in data["mines"])
        np.testing.assert_allclose(data["mines"][1]["position"], [0, -4.1 * 0.5 / 135, 0])
    finally:
        worker.stop()
