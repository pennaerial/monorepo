"""Supervisor test double; perception's sensor/worker behavior has separate tests."""

import pytest
from iarc_flight.modes import search_mode
from iarc_flight.perception import PerceptionStatus, PlaceholderDetector


class FakePerception:
    def __init__(self, node, vehicle, config, mine_map, detector=None):
        self.mine_map = mine_map
        self.clock_time = None
        self.frames_received = self.frames_processed = 0
        self.detector_factory = PlaceholderDetector
        self.status = PerceptionStatus("waiting", "Waiting for calibrated camera frames")

    def start(self):
        self.running = True

    def update(self):
        pass

    def stop(self):
        self.running = False

    def metadata(self):
        return dict(
            detector="placeholder",
            detection_available=False,
            frames_received=self.frames_received,
            frames_processed=self.frames_processed,
            detection_errors=0,
        )


@pytest.fixture
def fake_perception(monkeypatch):
    monkeypatch.setattr(search_mode, "Perception", FakePerception)
