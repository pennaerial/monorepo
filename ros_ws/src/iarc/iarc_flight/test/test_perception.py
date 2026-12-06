import math
import multiprocessing as mp
import time
from functools import partial
from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np
import pytest
from iarc_flight.minemap import FrameContext, MineMap, PixelDetection
from iarc_flight.perception import DetectorWorker, Perception, PerceptionConfig, PoseHistory


class FakeWorker:
    def __init__(self, *args):
        self.submitted, self.results = [], []
        self.stopped = False
        self.initialized = True

    def ready(self):
        return self.initialized

    def submit(self, image, context):
        self.submitted.append((image, context))
        return True

    def poll(self):
        return self.results.pop(0) if self.results else None

    def alive(self):
        return not self.stopped

    def stop(self):
        self.stopped = True


@pytest.fixture
def perception():
    node = Mock()
    node.get_clock.return_value.now.return_value.nanoseconds = 10_000_000_000
    wall = [0.0]
    vehicle = SimpleNamespace(px4_transport_path=lambda suffix: "fmu/" + suffix)
    component = Perception(
        node,
        vehicle,
        PerceptionConfig(use_sim_clock=False),
        MineMap(),
        worker_factory=FakeWorker,
        wall_time=lambda: wall[0],
    )
    component.start()
    component.test_wall = wall
    component._on_info(
        SimpleNamespace(width=200, height=200, k=[100, 0, 100, 0, 100, 100, 0, 0, 1], d=[])
    )
    yield component
    component.stop()


def add_pose(component, stamp, position=(0, 0, -3), quaternion=(1, 0, 0, 0)):
    component._on_position(
        SimpleNamespace(
            timestamp_sample=round(stamp * 1e6),
            x=position[0],
            y=position[1],
            z=position[2],
            xy_valid=True,
            z_valid=True,
            xy_reset_counter=0,
            z_reset_counter=0,
        )
    )
    component._on_attitude(SimpleNamespace(timestamp_sample=round(stamp * 1e6), q=quaternion))


def image(stamp=10):
    seconds = math.floor(stamp)
    return SimpleNamespace(
        width=200,
        height=200,
        header=SimpleNamespace(
            stamp=SimpleNamespace(sec=seconds, nanosec=round((stamp - seconds) * 1e9))
        ),
    )


def make_ready(component):
    add_pose(component, 9.95)
    add_pose(component, 10.05)
    component._on_image(image())
    component.update()
    assert component.status.state == "waiting"  # A queued image is not a detector result.


def test_delayed_image_uses_interpolated_exposure_pose_and_maps_result(perception):
    add_pose(perception, 9.95, (0, 0, -3))
    add_pose(perception, 10.05, (2, 0, -3))
    perception._on_image(image(10))
    perception.update()
    context = perception.worker.submitted[0][1]
    np.testing.assert_allclose(context.position, [1, 0, -3])
    perception.worker.results.append(([PixelDetection(100, 100, 0.9)], False, None))
    perception.update()
    np.testing.assert_allclose(perception.mine_map.mines[0].position, [1, 0, 0])
    assert perception.frames_processed == 1
    assert perception.status.state == "ready"


def test_quaternion_interpolation_uses_shortest_arc_and_normalizes():
    history = PoseHistory(max_gap=1)
    history.add(history.positions, 0, [0, 0, -3])
    history.add(history.positions, 1, [2, 0, -3])
    history.add(history.attitudes, 0, [1, 0, 0, 0])
    history.add(history.attitudes, 1, [-math.sqrt(0.5), 0, 0, -math.sqrt(0.5)])
    position, quaternion = history.sample(0.5)
    np.testing.assert_allclose(position, [1, 0, -3])
    np.testing.assert_allclose(quaternion, [math.cos(math.pi / 8), 0, 0, math.sin(math.pi / 8)])
    assert history.sample(-0.1) is None
    assert history.sample(1.1) is None


def test_images_wait_for_bracketing_pose_without_using_latest_pose(perception):
    add_pose(perception, 9.95)
    perception._on_image(image())
    perception.update()
    assert not perception.worker.submitted
    assert perception.status.state == "waiting"
    add_pose(perception, 10.05)
    perception.update()
    assert len(perception.worker.submitted) == 1


def test_reject_large_pose_gaps_and_bound_history():
    history = PoseHistory(seconds=2, max_gap=0.2)
    for stamp in [0, 1]:
        history.add(history.positions, stamp, [0, 0, -3])
        history.add(history.attitudes, stamp, [1, 0, 0, 0])
    assert history.sample(0.5) is None
    for index in range(1000):
        history.add(history.positions, index * 0.01, [0, 0, -3])
    assert len(history.positions) <= 201
    assert history.positions[-1][0] - history.positions[0][0] <= 2


def test_simulation_undoes_dds_offset_before_matching_image_time(perception):
    perception.config.use_sim_clock = True
    perception.config.px4_dds_time_sync = True
    perception._on_clock(SimpleNamespace(clock=SimpleNamespace(sec=10, nanosec=0)))
    add_pose(perception, 1000)
    assert not perception.history.positions  # Unknown registration is never guessed.
    perception._on_timesync(SimpleNamespace(source_protocol=2, estimated_offset=-990_000_000))
    add_pose(perception, 999.95, (0, 0, -3))
    add_pose(perception, 1000.05, (2, 0, -3))
    perception._on_image(image())
    perception.update()
    assert perception.status.state == "waiting"
    np.testing.assert_allclose(perception.worker.submitted[0][1].position, [1, 0, -3])
    perception._on_clock(SimpleNamespace(clock=SimpleNamespace(sec=9, nanosec=0)))
    assert perception.clock_time == 10
    perception._on_timesync(SimpleNamespace(source_protocol=2, estimated_offset=-989_000_000))
    assert not perception.history.positions
    assert not perception.history.attitudes


def test_unrelated_clocks_and_stale_frames_are_rejected(perception):
    add_pose(perception, 1)
    assert not perception.history.positions
    perception._on_image(image(1))
    perception._on_image(image(11))
    assert perception.frames_dropped == 2
    assert not perception.worker.submitted


def test_stale_images_and_pose_are_reported_after_startup(perception):
    make_ready(perception)
    perception.test_wall[0] = 11
    assert perception.status.state == "stale"
    assert "camera" in perception.status.reason
    perception.usable_received = 11
    assert perception.status.state == "stale"
    assert "attitude" in perception.status.reason


def test_duplicate_telemetry_does_not_refresh_pose_health(perception):
    make_ready(perception)
    perception.test_wall[0] = 3
    add_pose(perception, 10.05)
    perception.usable_received = 3
    assert perception.status.state == "stale"


def test_latest_frame_and_fusion_work_are_bounded(perception):
    perception.config.fusion_batch_size = 2
    make_ready(perception)
    for index in range(20):
        perception._on_image(image(10.001 + index * 0.002))
        perception.update()
    assert len(perception.worker.submitted) == 1
    assert perception.frames_dropped == 19
    perception.worker.results.append(([PixelDetection(100, 100, 0.9)] * 64, False, None))
    perception.update()
    assert perception.mine_map.mines[0].observations == 2
    assert len(perception.worker.submitted) == 1
    while perception.mine_map.pending:
        perception.update()
    assert len(perception.worker.submitted) == 2
    assert perception.mine_map.mines[0].observations == 64


def test_detector_timeout_is_latched_and_worker_is_terminated(perception):
    make_ready(perception)
    perception.test_wall[0] = 6
    perception.update()
    assert perception.status.state == "failed"
    assert "detector_timeout" in perception.status.reason
    assert perception.worker.stopped
    perception.update()
    assert perception.detection_errors == 1


def test_detector_initialization_has_a_separate_deadline(perception):
    perception.worker.initialized = False
    perception.update()
    assert perception.status.state == "starting"
    perception.test_wall[0] = 8  # Longer than the five-second frame deadline.
    perception.update()
    assert perception.status.state == "starting"
    assert not perception.worker.submitted
    assert perception.job is None
    perception.worker.initialized = True
    make_ready(perception)
    assert perception.job[1] == 8
    perception.test_wall[0] = 9
    perception.worker.results.append(([], False, None))
    perception.update()
    assert perception.status.state == "ready"


def test_hung_detector_initialization_is_bounded(perception):
    perception.worker.initialized = False
    perception.test_wall[0] = perception.config.detector_startup_timeout + 1
    perception.update()
    assert perception.status.state == "failed"
    assert "detector_startup_timeout" in perception.status.reason
    assert perception.worker.stopped
    assert not perception.worker.submitted


def test_detector_exception_and_process_death_are_visible(perception):
    make_ready(perception)
    perception.worker.results.append(([], False, "Recognition failed"))
    perception.update()
    assert perception.status.state == "failed"
    assert "Recognition failed" in perception.status.reason


def test_unexpected_worker_exit_is_visible(perception):
    make_ready(perception)
    perception.worker.stopped = True
    perception.update()
    assert perception.status.state == "failed"
    assert "exited unexpectedly" in perception.status.reason


def test_detector_initialization_error_is_visible_before_camera_arrives(perception):
    perception.worker.results.append(([], False, "Model could not load"))
    perception.update()
    assert perception.status.state == "failed"
    assert "Model could not load" in perception.status.reason


def test_waiting_image_does_not_become_fresh_when_finally_submitted(perception):
    add_pose(perception, 9.95)
    perception._on_image(image())
    perception.test_wall[0] = 11
    add_pose(perception, 10.05)
    perception.update()
    assert perception.status.state == "stale"


def test_stale_time_sync_is_not_used_for_pose_matching(perception):
    perception.config.use_sim_clock = True
    perception.config.px4_dds_time_sync = True
    perception._on_clock(SimpleNamespace(clock=SimpleNamespace(sec=10, nanosec=0)))
    perception._on_timesync(SimpleNamespace(source_protocol=2, estimated_offset=-990_000_000))
    perception.test_wall[0] = 6
    add_pose(perception, 1000)
    assert not perception.history.positions
    assert "time synchronization" in perception.sync_reason


def test_simulation_matches_raw_px4_timestamps_without_dds_offset(perception):
    perception.config.use_sim_clock = True
    perception._on_clock(SimpleNamespace(clock=SimpleNamespace(sec=10, nanosec=0)))
    make_ready(perception)
    assert perception.offset_received is None
    assert perception.last_submitted_stamp == 10


def test_simulation_rejects_epoch_telemetry_when_raw_timestamps_expected(perception):
    perception.config.use_sim_clock = True
    perception._on_clock(SimpleNamespace(clock=SimpleNamespace(sec=10, nanosec=0)))
    add_pose(perception, 1_790_000_000)
    assert not perception.history.positions
    assert "image clock" in perception.sync_reason


def test_position_frame_reset_invalidates_map_registration(perception):
    make_ready(perception)
    perception._on_position(
        SimpleNamespace(xy_valid=True, z_valid=True, xy_reset_counter=1, z_reset_counter=0)
    )
    assert perception.status.state == "failed"
    assert "frame reset" in perception.status.reason


def test_shutdown_drops_pending_work_and_ignores_late_frames(perception):
    make_ready(perception)
    received = perception.frames_received
    perception.stop()
    perception.stop()
    perception._on_image(image())
    assert perception.frames_received == received
    assert perception.worker.stopped
    assert perception.status.state == "stopped"
    assert perception.node.destroy_subscription.call_count == 4


@pytest.mark.parametrize("invalid", ["distorted", "singular", "nonfinite"])
def test_distorted_or_singular_calibration_does_not_start_processing(perception, invalid):
    perception._on_info(
        SimpleNamespace(
            width=200,
            height=200,
            k=[100, 0, 100, 0, 100, 100, 0, 0, 0 if invalid == "singular" else 1],
            d=[float("nan") if invalid == "nonfinite" else 0.1] if invalid != "singular" else [],
        )
    )
    make_image = image()
    perception._on_image(make_image)
    assert perception.info is None
    assert not perception.worker.submitted


class ManyDetections:
    def detect(self, image, context):
        return (PixelDetection(1, 1, 0.9) for _ in range(1000))


class HangingDetector:
    def __init__(self, started):
        self.started = started

    def detect(self, image, context):
        self.started.set()
        time.sleep(60)
        return []


class InitializingDetector:
    def __init__(self, started, release):
        started.set()
        release.wait(30)

    def detect(self, image, context):
        return []


def test_real_worker_reports_ready_only_after_detector_initializes():
    context = mp.get_context("spawn")
    started, release = context.Event(), context.Event()
    worker = DetectorWorker(partial(InitializingDetector, started, release), 16)
    try:
        assert started.wait(15)
        assert not worker.ready()
        release.set()
        deadline = time.monotonic() + 5
        while not worker.ready() and time.monotonic() < deadline:
            time.sleep(0.01)
        assert worker.ready()
    finally:
        worker.stop()


def test_real_worker_caps_large_results():
    worker = DetectorWorker(ManyDetections, 16)
    try:
        worker.submit(
            image(),
            FrameContext(10, (0, 0, -3), (1, 0, 0, 0), (1, 0, 0, 0, 1, 0, 0, 0, 1), 200, 200),
        )
        deadline = time.monotonic() + 15
        result = None
        while result is None and time.monotonic() < deadline:
            result = worker.poll()
            time.sleep(0.01)
        assert result is not None
        detections, truncated, error = result
        assert len(detections) == 16 and truncated and error is None
    finally:
        worker.stop()
    assert not worker.alive()


def test_real_hung_worker_can_be_stopped_without_waiting_for_detector():
    started = mp.get_context("spawn").Event()
    worker = DetectorWorker(partial(HangingDetector, started), 16)
    try:
        worker.submit(image(), None)
        assert started.wait(15)
        before = time.monotonic()
        worker.stop()
        assert time.monotonic() - before < 0.5
        assert not worker.alive()
    finally:
        worker.stop()
