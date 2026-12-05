import json
from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np
import pytest
from iarc_flight.modes import search_mode
from iarc_flight.modes.search_mode import SearchMode, SearchParams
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
        local_position=SimpleNamespace(x=0, y=0, z=-3, vx=0, vy=0, vz=0),
        vehicle_attitude=SimpleNamespace(q=[1, 0, 0, 0]),
        publish_trajectory_setpoint=Mock(),
    )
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


def finish_leg(mode):
    p, k = mode.vehicle.local_position, mode._target
    p.x, p.y, p.z = k.x, k.y, k.z
    mode.follower.complete = True
    mode.on_update(0.1)


def test_latest_path_waits_until_aircraft_stops(mode):
    feed_camera(mode)
    mode.on_update(0.1)
    old_target = mode._target
    mode.replace_path([Keyframe(x=20, y=1, z=-3, yaw=0)])
    mode.replace_path([Keyframe(x=30, y=2, z=-3, yaw=0)])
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
    assert mode._completed_legs == 15  # 14 survey targets, then home.
    np.testing.assert_allclose(mode._hold, [0, 0, -3])
    mode.on_exit()
    data = json.loads(open(mode.params.output_path).read())
    assert data["search_complete"] is True
    assert data["mines"] == [] and data["detection_available"] is False
    assert data["detector"] == "placeholder"
    assert not mode.perception.running


def test_empty_replacement_at_home_finishes_without_zero_length_plan(mode):
    feed_camera(mode)
    mode.replace_path([])
    mode.on_update(0.1)
    mode.on_update(0.1)
    assert mode.check_status() == "complete"
    assert mode.follower.config is None


def test_wait_for_camera_then_fail_without_starting_path(mode):
    mode.on_update(11)
    assert mode.check_status() == "failed"
    assert mode.follower.config is None
    mode.vehicle.publish_trajectory_setpoint.assert_called()


def test_planning_and_settling_failures(mode):
    feed_camera(mode)
    mode.on_update(0.1)
    mode.follower.complete = True  # Trajectory ended, aircraft has not reached target.
    mode.vehicle.local_position.x = 2.0
    mode.on_update(11)
    assert mode.check_status() == "failed"
    np.testing.assert_allclose(
        mode.vehicle.publish_trajectory_setpoint.call_args.args[0], [2, 0, -3]
    )


def test_planner_exception_becomes_landing_transition(mode):
    feed_camera(mode)
    mode.follower.on_update = Mock(side_effect=RuntimeError("planner failed"))
    mode.on_update(0.1)
    assert mode.check_status() == "failed"
    assert "planner failed" in mode._reason


def test_planning_timeout(mode):
    feed_camera(mode)
    mode.follower.on_update = Mock()  # Trajectory remains None while planning.
    mode.on_update(31)
    assert mode.check_status() == "failed"
    assert "timed out" in mode._reason


def test_invalid_replacement_does_not_change_pending_path(mode):
    mode.replace_path([Keyframe(x=10, y=0, z=-3, yaw=0)])
    with pytest.raises(ValueError):
        mode.replace_path([Keyframe(x=float("nan"), y=0, z=-3, yaw=0)])
    assert mode.planner.pending_path[0].x == 10


def test_export_failure_does_not_escape_mode_exit(mode):
    mode.mine_map.save = Mock(side_effect=OSError("read only"))
    mode.on_exit()
    mode.node.get_logger().error.assert_called()


def test_slow_simulation_uses_clock_and_not_wall_or_dds_time(mode):
    feed_camera(mode)
    mode.params.use_sim_clock = True
    mode.perception.clock_time = 1.0
    mode.on_update(0.1)
    mode.follower.on_update = Mock()
    mode.perception.clock_time = 1.1
    mode.on_update(2.0)  # 0.1 s of flight, despite 2 s on the wall clock.
    mode.follower.on_update.assert_called_once_with(pytest.approx(0.1))
    mode.follower.on_update.reset_mock()
    mode.perception.clock_time = 1.1
    mode.on_update(2.0)  # Repeated telemetry must not advance the trajectory.
    mode.follower.on_update.assert_called_once_with(0.0)


def test_missing_sim_clock_prevents_flight(mode):
    feed_camera(mode)
    mode.params.use_sim_clock = True
    mode.on_update(11)
    assert mode.check_status() == "failed"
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
    assert mode.check_status() == "failed"
    assert "Camera or detector unavailable" in mode._reason
    mode.follower.on_update.assert_not_called()


def test_prunesweep_planner_flies_move_then_scan_legs_and_exports_answer(
    monkeypatch, tmp_path, fake_perception
):
    monkeypatch.setattr(search_mode, "TrajectoryFollower", FakeFollower)
    vehicle = SimpleNamespace(
        name="uav_test",
        local_position=SimpleNamespace(x=0, y=0, z=-3, vx=0, vy=0, vz=0),
        vehicle_attitude=SimpleNamespace(q=[1, 0, 0, 0]),
        publish_trajectory_setpoint=Mock(),
    )
    mode = SearchMode()
    params = SearchParams(
        output_path=str(tmp_path / "map.json"),
        use_sim_clock=False,
        planner="prunesweep",
        transit_speed=4.0,
        deadline=1.0,
    )
    mode.initialize(Mock(), vehicle, params)
    mode.on_enter()
    feed_camera(mode)
    mode.on_update(0.1)
    assert mode._target.mode == "move"
    assert mode.follower.config.v_max == {"scan": 2.0, "move": 4.0}
    assert mode.follower.config.keyframes[0].mode == "move"
    finish_leg(mode)
    mode.on_update(0.1)
    assert mode._target.mode == "scan"
    for _ in range(50):  # No frames reach coverage here, so the deadline ends the survey.
        if mode._leg_active:
            finish_leg(mode)
        else:
            mode.on_update(0.1)
        if mode.check_status() == "complete":
            break
    assert mode.check_status() == "complete"
    mode.on_exit()
    data = json.loads(open(params.output_path).read())
    assert data["planner"] == "prunesweep" and data["survey_end"] == "deadline"
    assert data["answer"]["proven"] is False
