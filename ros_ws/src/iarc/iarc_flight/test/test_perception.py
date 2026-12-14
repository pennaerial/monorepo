"""Check the intentionally simple image -> pose -> detection -> map pipeline."""

from types import SimpleNamespace
from unittest.mock import Mock

import pytest
from iarc_flight.minemap import MineMap
from iarc_flight.perception import Perception, PerceptionConfig
from test_detection import scene


@pytest.fixture
def perception():
    component = Perception(
        Mock(),
        SimpleNamespace(px4_transport_path=lambda topic: topic),
        PerceptionConfig(use_sim_clock=False),
        MineMap(),
    )
    component.start()
    yield component
    component.stop()


def feed_frame(component, stamp=1.0):
    image, context = scene()
    image.header = SimpleNamespace(stamp=SimpleNamespace(sec=int(stamp), nanosec=0))
    component._on_info(SimpleNamespace(width=image.width, height=image.height, k=context.k, d=[]))
    component._on_position(
        SimpleNamespace(
            timestamp_sample=int(stamp * 1e6),
            xy_valid=True,
            z_valid=True,
            xy_reset_counter=0,
            z_reset_counter=0,
            x=0,
            y=0,
            z=-4,
        )
    )
    component._on_attitude(SimpleNamespace(timestamp_sample=int(stamp * 1e6), q=(1, 0, 0, 0)))
    component._on_image(image)


def test_image_detection_projection_and_merging(perception):
    assert perception.status.state == "waiting"
    for stamp in (1, 2):
        feed_frame(perception, stamp)
        perception.update()
    assert perception.status.state == "ready"
    assert len(perception.mine_map.mines) == 2
    assert all(m.observations == 2 for m in perception.mine_map.mines)
    assert perception.metadata()["frames_processed"] == 2


def test_unmatched_image_waits_for_pose(perception):
    feed_frame(perception)
    perception.positions.clear()
    perception.update()
    assert perception.frames_processed == 0
    assert perception.status.state == "waiting"


def test_pose_in_different_clock_is_not_used(perception):
    feed_frame(perception)
    perception.positions.clear()
    perception.positions.append((100, (0, 0, -4), 0))
    perception.update()
    assert not perception.mine_map.mines


def test_camera_and_pose_staleness(perception):
    feed_frame(perception)
    perception.update()
    perception.last_frame -= perception.config.camera_timeout + 1
    assert perception.status.state == "stale"
    feed_frame(perception, 2)
    perception.update()
    stamp, position, received = perception.positions[-1]
    perception.positions[-1] = stamp, position, received - perception.config.pose_timeout - 1
    assert perception.status.state == "stale"


def test_frame_reset_and_detector_errors_are_failures(perception):
    feed_frame(perception)
    perception._on_position(
        SimpleNamespace(
            xy_valid=True,
            z_valid=True,
            xy_reset_counter=1,
            z_reset_counter=0,
            timestamp_sample=1_000_000,
            x=0,
            y=0,
            z=-4,
        )
    )
    assert perception.status.state == "failed"
    assert "reset" in perception.status.reason
    perception.error = None
    perception.detector.detect = Mock(side_effect=ValueError("bad image"))
    perception.update()
    assert perception.status.state == "failed"
    assert "bad image" in perception.status.reason


def test_distorted_camera_is_rejected(perception):
    feed_frame(perception)
    perception.info.d = [0.1]
    perception._on_info(perception.info)
    perception.update()
    assert perception.frames_processed == 0


def test_stop_releases_subscriptions_once(perception):
    perception.stop()
    perception.stop()
    assert perception.node.destroy_subscription.call_count == 4
    assert perception.status.state == "stopped"


def test_no_clock_subscription_in_perception(perception):
    assert all(
        call.args[1] != "/clock" for call in perception.node.create_subscription.call_args_list
    )
