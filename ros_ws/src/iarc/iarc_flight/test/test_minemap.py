import json
import math
from dataclasses import replace

import numpy as np
import pytest
from iarc_flight.minemap import (
    FrameContext,
    MineMap,
    PixelDetection,
    project_detection,
)
from iarc_flight.perception import PlaceholderDetector
from iarc_flight.survey_grid import Coverage, FieldGrid


@pytest.fixture
def frame():
    return FrameContext(
        1.0, (10, 20, -3), (1, 0, 0, 0), (100, 0, 100, 0, 100, 100, 0, 0, 1), 200, 200
    )


def test_downward_projection_axes_and_mount_offset(frame):
    np.testing.assert_allclose(project_detection(PixelDetection(100, 100, 1), frame), [10, 20, 0])
    np.testing.assert_allclose(
        project_detection(PixelDetection(150, 100, 1), frame), [10, 21.55, 0]
    )
    np.testing.assert_allclose(project_detection(PixelDetection(100, 50, 1), frame), [11.55, 20, 0])
    rotated = replace(frame, attitude=(math.sqrt(0.5), 0, 0, math.sqrt(0.5)))
    np.testing.assert_allclose(
        project_detection(PixelDetection(150, 100, 1), rotated), [8.45, 20, 0]
    )


def test_reject_bad_pixels_calibration_attitude_and_upward_rays(frame):
    for pixel in [
        PixelDetection(-1, 0, 1),
        PixelDetection(200, 0, 1),
        PixelDetection(100, 100, float("nan")),
    ]:
        assert project_detection(pixel, frame) is None
    centre = PixelDetection(100, 100, 1)
    assert project_detection(centre, replace(frame, k=(0,) * 9)) is None
    assert project_detection(centre, replace(frame, attitude=(0, 0, 0, 0))) is None
    assert project_detection(centre, replace(frame, attitude=(0, 1, 0, 0))) is None
    assert project_detection(centre, replace(frame, position=(0, 0, 3))) is None


def test_mapping_association_and_json(tmp_path):
    mine_map = MineMap(0.1)
    mine_map.observe([1, 2, 0], 0.8, 10)
    mine_map.observe([1.02, 2.02, 0], 1.0, 11)
    mine_map.observe([2, 2, 0], 0.7, 12)
    mine_map.observe([float("nan"), 2, 0], 1, 13)
    assert len(mine_map.mines) == 2
    a = mine_map.mines[0]
    np.testing.assert_allclose(a.position, [1.01, 2.01, 0])
    assert a.observations == 2
    assert a.confidence == pytest.approx(0.9)
    assert (a.first_seen, a.last_seen) == (10, 11)
    path = tmp_path / "nested" / "map.json"
    mine_map.save(path, {"detector": "test"})
    data = json.loads(path.read_text())
    assert data["frame"] == "local_ned"
    assert data["mines"][0]["observations"] == 2
    assert len(list(path.parent.iterdir())) == 1  # No temporary file left behind.


def test_placeholder_does_not_invent_mines(frame, tmp_path):
    detector = PlaceholderDetector()
    assert detector.detect(object(), frame) == []
    assert detector.available is False
    path = tmp_path / "map.json"
    MineMap().save(path, {"detector": detector.name, "detection_available": detector.available})
    data = json.loads(path.read_text())
    assert data["mines"] == []
    assert data["detection_available"] is False


def test_frame_projection_is_cached_and_fusion_is_incremental(frame, monkeypatch):
    from iarc_flight import minemap

    original = minemap.FrameProjector
    builds = []

    def projector(*args):
        builds.append(args)
        return original(*args)

    monkeypatch.setattr(minemap, "FrameProjector", projector)
    mine_map = MineMap()
    coverage = Coverage(FieldGrid(origin_enu=(-20, 0, 0)))
    mine_map.coverage = coverage
    mine_map.start_frame(frame, [PixelDetection(100, 100, 1)] * 10)
    assert (coverage.looks > 0).any()
    assert mine_map.update(max_detections=3, time_budget=1) == 3
    assert mine_map.pending
    assert mine_map.mines[0].observations == 3
    mine_map.update(max_detections=10, time_budget=1)
    assert len(builds) == 1
    assert not mine_map.pending
    assert mine_map.mines[0].observations == 10
