import json
from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np
import pytest
from iarc_flight.modes import search_mode
from iarc_flight.modes.search_mode import SearchMode, SearchParams
from iarc_flight.modes.stop_mode import StopMode, StopParams
from iarc_flight.perception import PerceptionStatus
from iarc_flight.trajectories.min_snap import Keyframe


class FakeFollower:
    def initialize(self, node, vehicle, params):
        self.trajectory = None
        self.config = None
        self.complete = False

    def set_trajectory(self, config):
        self.config = config
        self.complete = False
        self.trajectory = None

    def on_update(self, dt):
        self.trajectory = object()

    def check_status(self):
        return "complete" if self.complete else "continue"

    def cancel_planning(self):
        pass

    def on_exit(self):
        pass


@pytest.fixture
def mode(monkeypatch, tmp_path, fake_perception):
    monkeypatch.setattr(search_mode, "TrajectoryFollower", FakeFollower)
    node = Mock()
    vehicle = SimpleNamespace(
        name="uav_test",
        local_position=SimpleNamespace(x=0, y=0, z=-3, vx=0, vy=0, vz=0, heading=0),
        yaw=0,
        vehicle_attitude=SimpleNamespace(q=[1, 0, 0, 0]),
        publish_trajectory_setpoint=Mock(),
    )
    stop = StopMode()
    stop.initialize(node, vehicle, StopParams())
    mode = SearchMode()
    mode.initialize(
        node, vehicle, SearchParams(output_path=str(tmp_path / "map.json"), use_sim_clock=False)
    )
    mode.on_enter()
    yield mode
    if mode._running:
        mode.on_exit()


def feed_camera(mode):
    mode.perception.status = PerceptionStatus("ready", "Synchronized frames available")


def test_detector_startup_holds_flight_without_using_camera_startup_deadline(mode):
    mode.perception.status = PerceptionStatus("starting", "Initializing mine detector")
    mode.on_update(mode.params.camera_timeout + 1)
    assert mode.check_status() == "continue"
    assert mode.follower.config is None
    assert mode._elapsed == 0
    mode.perception.status = PerceptionStatus("waiting", "Waiting for first mine detector result")
    mode.on_update(1)
    assert mode.check_status() == "continue"
    assert mode.follower.config is None
    feed_camera(mode)
    mode.on_update(0.1)
    assert mode.follower.config is not None


def finish_leg(mode):
    p, k = mode.vehicle.local_position, mode._target
    p.x, p.y, p.z = k.x, k.y, k.z
    mode.follower.complete = True
    mode.on_update(0.1)


def test_latest_path_waits_until_aircraft_stops(mode):
    feed_camera(mode)
    mode.on_update(0.1)
    old_target = mode._target
    mode.planner.replace_path([Keyframe(x=20, y=1, z=-3, yaw=0)])
    mode.planner.replace_path([Keyframe(x=30, y=2, z=-3, yaw=0)])
    mode.on_update(0.1)
    assert mode._target is old_target
    finish_leg(mode)
    assert not mode._leg_active
    mode.vehicle.local_position.vx = 1
    mode.on_update(0.1)
    assert mode._target is old_target
    mode.vehicle.local_position.vx = 0
    mode.on_update(0.1)
    assert (mode._target.x, mode._target.y) == (30, 2)


def test_full_search_and_return_exports_explicit_placeholder_map(mode):
    feed_camera(mode)
    for _ in range(50):
        if mode._leg_active:
            finish_leg(mode)
        else:
            mode.on_update(0.1)
        if mode.check_status() == "complete":
            break
    assert mode.check_status() == "complete"
    assert mode._completed_legs == 9  # Eight survey targets, then home.
    home = mode.planner.home
    np.testing.assert_allclose([home.x, home.y, home.z], [0, 0, -3])
    mode.on_exit()
    data = json.loads(open(mode.params.output_path).read())
    assert data["search_complete"] is True
    assert data["mines"] == [] and data["detection_available"] is False
    assert data["detector"] == "placeholder"
    assert not mode.perception.running


def test_empty_replacement_at_home_finishes_without_zero_length_plan(mode):
    feed_camera(mode)
    mode.planner.replace_path([])
    mode.on_update(0.1)
    mode.on_update(0.1)
    assert mode.check_status() == "complete"
    assert mode.follower.config is None


def test_wait_for_camera_then_fail_without_starting_path(mode):
    mode.on_update(11)
    assert mode.check_status() == "stop"
    assert mode.stop_planner.engaged
    assert mode.follower.config is None
    mode.vehicle.publish_trajectory_setpoint.assert_called()


def test_planning_and_settling_failures(mode):
    feed_camera(mode)
    mode.on_update(0.1)
    mode.follower.complete = True  # Trajectory ended, aircraft has not reached target.
    mode.vehicle.local_position.x = 2.0
    mode.on_update(11)
    assert mode.check_status() == "stop"
    np.testing.assert_allclose(
        mode.vehicle.publish_trajectory_setpoint.call_args.args[0], [2, 0, -3]
    )


def test_planner_exception_becomes_stop_transition(mode):
    feed_camera(mode)
    mode.follower.on_update = Mock(side_effect=RuntimeError("planner failed"))
    mode.on_update(0.1)
    assert mode.check_status() == "stop"
    assert "planner failed" in mode._reason


def test_planning_timeout(mode):
    feed_camera(mode)
    mode.follower.on_update = Mock()  # Trajectory remains None while planning.
    mode.on_update(31)
    assert mode.check_status() == "stop"
    assert "timed out" in mode._reason


def test_invalid_replacement_does_not_change_pending_path(mode):
    mode.planner.replace_path([Keyframe(x=10, y=0, z=-3, yaw=0)])
    with pytest.raises(ValueError):
        mode.planner.replace_path([Keyframe(x=float("nan"), y=0, z=-3, yaw=0)])
    assert mode.planner.pending_path[0].x == 10


def test_export_failure_does_not_escape_mode_exit(mode):
    mode.mine_map.save = Mock(side_effect=OSError("read only"))
    mode.on_exit()
    mode.node.get_logger().error.assert_called()


def test_slow_simulation_uses_clock_and_not_wall_or_dds_time(mode):
    feed_camera(mode)
    mode.params.use_sim_clock = True
    mode.clock_time = 1.0
    mode.on_update(0.1)
    mode.follower.on_update = Mock()
    mode.clock_time = 1.1
    mode.on_update(2.0)  # 0.1 s of flight, despite 2 s on the wall clock.
    mode.follower.on_update.assert_called_once_with(pytest.approx(0.1))
    mode.follower.on_update.reset_mock()
    mode.clock_time = 1.1
    mode.on_update(2.0)  # Repeated telemetry must not advance the trajectory.
    mode.follower.on_update.assert_called_once_with(0.0)


def test_missing_sim_clock_prevents_flight(mode):
    feed_camera(mode)
    mode.params.use_sim_clock = True
    mode.on_update(11)
    assert mode.check_status() == "stop"
    assert "No simulation clock" in mode._reason
    assert mode.follower.config is None


def test_shutdown_exports_partial_map_and_cleanup_is_idempotent(mode):
    shutdown_hook = mode.node.context.on_shutdown.call_args.args[0]
    shutdown_hook()
    mode.on_exit()  # A later mode-manager cleanup must not repeat resource destruction.
    data = json.loads(open(mode.params.output_path).read())
    assert data["search_complete"] is False
    assert data["reason"] == "search interrupted before completion"
    assert not mode.perception.running


def test_real_ros_context_shutdown_saves_map(monkeypatch, tmp_path, fake_perception):
    import rclpy
    from rclpy.context import Context

    monkeypatch.setattr(search_mode, "TrajectoryFollower", FakeFollower)
    context = Context()
    rclpy.init(context=context, domain_id=174)
    node = rclpy.create_node("iarc_shutdown_test", context=context)
    vehicle = SimpleNamespace(name="shutdown_test", local_position=None)
    output = tmp_path / "shutdown_map.json"
    mode = SearchMode()
    try:
        stop = StopMode()
        stop.initialize(node, vehicle, StopParams())
        mode.initialize(node, vehicle, SearchParams(output_path=str(output)))
        mode.on_enter()
        context.shutdown()
        assert mode._running is False
        assert json.loads(output.read_text())["search_complete"] is False
    finally:
        if mode._running:
            mode.on_exit()
        node.destroy_node()
        if context.ok():
            context.shutdown()


@pytest.mark.parametrize("state", ["stale", "failed"])
def test_lost_perception_ends_search_without_another_flight_update(mode, state):
    feed_camera(mode)
    mode.on_update(0.1)
    mode.follower.on_update = Mock()
    mode.perception.status = PerceptionStatus(state, "Camera or detector unavailable")
    mode.on_update(0.1)
    assert mode.check_status() == "stop"
    assert "Camera or detector unavailable" in mode._reason
    mode.follower.on_update.assert_not_called()


def test_search_owns_clock_subscription_and_cleans_it_up(mode):
    mode._on_clock(SimpleNamespace(clock=SimpleNamespace(sec=3, nanosec=500_000_000)))
    assert mode.clock_time == 3.5
    mode._on_clock(SimpleNamespace(clock=SimpleNamespace(sec=2, nanosec=0)))
    assert mode.clock_time == 3.5
    mode.clock_sub = object()
    subscription = mode.clock_sub
    mode.on_exit()
    mode.node.destroy_subscription.assert_called_with(subscription)
