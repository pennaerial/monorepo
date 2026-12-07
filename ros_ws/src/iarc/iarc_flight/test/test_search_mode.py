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
        self.params = params
        self.trajectory = None
        self.config = None
        self.complete = False
        self.planning = None
        self.plan_start = 0.0

    def prepare(self):
        self.prepared_config = self.params.trajectory
        self.planning = object()
        self.plan_start = search_mode.time.perf_counter()

    def on_update(self, dt):
        self.config = self.params.trajectory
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


def test_camera_startup_waits_without_starting_tracking(mode):
    mode.on_update(1)
    assert mode.check_status() == "continue"
    assert mode.follower.config is None
    feed_camera(mode)
    mode.on_update(0.1)
    assert mode.follower.config is not None


def test_full_route_is_prepared_on_entry_before_camera_is_ready(mode, monkeypatch):
    config = mode.follower.prepared_config
    assert len(config.keyframes) == 79
    assert config.time_optimal
    assert mode.follower.trajectory is None
    monkeypatch.setattr(search_mode, "plan_path", Mock(side_effect=AssertionError("Replanned")))
    mode.follower.prepare = Mock(side_effect=AssertionError("Prepared again"))
    feed_camera(mode)
    mode.on_update(0.1)
    mode.on_update(0.1)
    assert mode.follower.config is config


def test_all_waypoints_are_configured_once_without_stopping_between_them(mode):
    feed_camera(mode)
    mode.vehicle.local_position.vx = 1  # No pre-leg speed gate.
    mode.on_update(0.1)
    config = mode.follower.config
    assert len(config.keyframes) == 79
    assert config.keyframes == mode.waypoints
    assert config.keyframes[-1].x == 7
    assert config.keyframes[-1].y > 0  # Final lane endpoint, not the takeoff position.
    mode.vehicle.local_position.x = config.keyframes[0].x
    mode.vehicle.local_position.y = config.keyframes[0].y
    mode._publish_stop = Mock()
    for _ in range(3):
        mode.on_update(0.1)
    assert mode.follower.config is config
    assert mode.check_status() == "continue"
    mode._publish_stop.assert_not_called()


def test_route_skips_coincident_points_without_adding_a_return(mode, monkeypatch):
    mode.on_exit()
    monkeypatch.setattr(
        search_mode,
        "plan_path",
        lambda *args: [Keyframe(x=x, y=0, z=-3, yaw=0) for x in (0, 1, 1, 1.1)],
    )
    mode.on_enter()
    feed_camera(mode)
    mode.on_update(0.1)
    assert [k.x for k in mode.follower.config.keyframes] == [1, 1.1]


def test_full_search_stops_at_last_waypoint_and_exports_map(mode):
    feed_camera(mode)
    mode.on_update(0.1)
    mode.follower.complete = True
    mode.on_update(0.1)  # Being at the takeoff position must not complete the survey.
    assert mode.check_status() == "continue"
    endpoint = mode.waypoints[-1]
    pos = mode.vehicle.local_position
    pos.x, pos.y, pos.z = endpoint.x, endpoint.y, endpoint.z
    mode.on_update(0.1)
    assert mode.check_status() == "complete"
    mode.on_exit()
    data = json.loads(open(mode.params.output_path).read())
    assert data["search_complete"] is True
    assert data["planned_waypoints"] == 79
    assert data["mines"] == [] and data["detection_available"] is False
    assert data["detector"] == "placeholder"
    assert not mode.perception.running


def test_empty_survey_finishes_without_zero_length_plan(mode, monkeypatch):
    mode.on_exit()
    monkeypatch.setattr(search_mode, "plan_path", lambda *args: [])
    mode.on_enter()
    feed_camera(mode)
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


def test_elapsed_trajectory_waits_for_final_endpoint_arrival(mode):
    feed_camera(mode)
    mode.on_update(0.1)
    mode.follower.complete = True
    mode.vehicle.local_position.x = 2
    mode.on_update(0.1)
    assert mode.check_status() == "continue"
    endpoint = mode.waypoints[-1]
    pos = mode.vehicle.local_position
    pos.x, pos.y, pos.z = endpoint.x, endpoint.y, endpoint.z
    mode.vehicle.local_position.vx = 1
    mode.on_update(0.1)
    assert mode.check_status() == "continue"
    mode.vehicle.local_position.vx = 0
    mode.on_update(0.1)
    assert mode.check_status() == "complete"


def test_planner_exception_becomes_stop_transition(mode):
    feed_camera(mode)
    mode.follower.on_update = Mock(side_effect=RuntimeError("planner failed"))
    mode.on_update(0.1)
    assert mode.check_status() == "stop"
    assert "planner failed" in mode._reason


@pytest.mark.parametrize("camera_ready", [False, True])
def test_planning_timeout_uses_submission_wall_time(mode, monkeypatch, camera_ready):
    if camera_ready:
        feed_camera(mode)
    mode.follower.on_update = Mock()
    monkeypatch.setattr(search_mode.time, "perf_counter", lambda: mode.follower.plan_start + 31)
    mode.on_update(0.1)  # Even a short update must include the startup wait.
    assert mode.check_status() == "stop"
    assert "timed out" in mode._reason
    mode.follower.on_update.assert_not_called()


def test_planning_timeout_does_not_count_loop_delta_or_expire_active_tracking(mode, monkeypatch):
    feed_camera(mode)
    mode.follower.on_update = Mock()
    monkeypatch.setattr(search_mode.time, "perf_counter", lambda: mode.follower.plan_start + 2)
    mode.on_update(31)  # Only two seconds have actually passed since submission.
    assert mode.check_status() == "continue"
    mode.follower.trajectory = object()
    monkeypatch.setattr(search_mode.time, "perf_counter", lambda: mode.follower.plan_start + 60)
    mode.on_update(0.1)
    assert mode.check_status() == "continue"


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


def test_search_uses_time_optimal_parameter(mode, monkeypatch):
    mode.on_exit()
    mode.params.time_optimal = False
    monkeypatch.setattr(
        search_mode, "plan_path", lambda *args: [Keyframe(x=5, y=0, z=-3, yaw=0, T=4)]
    )
    mode.on_enter()
    config = mode.follower.prepared_config
    assert config.time_optimal is False
    assert config.keyframes[0].T == 4


def test_flight_command_precedes_frame_processing_and_new_failure_brakes(mode):
    feed_camera(mode)
    events = []
    mode.follower.on_update = Mock(side_effect=lambda dt: events.append("control"))

    def failed_frame():
        events.append("perception")
        mode.perception.status = PerceptionStatus("failed", "Detector failed")

    mode.perception.update = failed_frame
    mode.on_update(0.1)
    assert events == ["control", "perception"]
    assert mode.check_status() == "stop"
    assert mode.stop_planner.engaged


@pytest.mark.parametrize("initial_state", ["waiting", "ready"])
def test_perception_updates_once_per_tick_during_startup_and_tracking(mode, initial_state):
    mode.perception.status = PerceptionStatus(initial_state, "Initial camera state")
    mode.perception.update = Mock(side_effect=lambda: feed_camera(mode))
    mode.follower.on_update = Mock()

    mode.on_update(0.1)
    mode.perception.update.assert_called_once_with()
    assert mode.follower.on_update.call_count == (1 if initial_state == "ready" else 0)
    assert mode.check_status() == "continue"

    mode.perception.update.reset_mock()
    mode.follower.on_update.reset_mock()
    mode.on_update(0.1)
    mode.perception.update.assert_called_once_with()
    mode.follower.on_update.assert_called_once_with(0.1)
