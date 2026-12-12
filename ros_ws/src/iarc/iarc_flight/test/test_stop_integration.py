import json
from concurrent.futures import Future
from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np
import pytest
import yaml
from iarc_flight import tracking
from iarc_flight.modes.search_mode import SearchMode, SearchParams
from iarc_flight.modes.stop_mode import StopMode, StopParams
from iarc_flight.modes.track_mode import TrackMode, TrackParams
from iarc_flight.perception import PerceptionStatus
from iarc_flight.runtime.gps import RTK_FIXED
from iarc_flight.runtime.stop import StopPlanner
from iarc_flight.trajectories.min_snap import Keyframe, MinSnapConfig


@pytest.fixture
def mission(monkeypatch, fake_perception):
    executor = Mock()
    executor.submit.side_effect = lambda *args: Future()
    monkeypatch.setattr(tracking, "planner", lambda: executor)
    node = Mock()
    node.get_clock.return_value.now.return_value.nanoseconds = 1_000_000_000
    vehicle = SimpleNamespace(
        local_position=SimpleNamespace(x=0, y=0, z=-3, vx=2, vy=0, vz=0, heading=0),
        yaw=0,
        publish_trajectory_setpoint=Mock(),
        px4_transport_path=lambda topic: f"/uav_test/fmu/{topic}",
    )
    stop = StopMode()
    stop.initialize(node, vehicle, StopParams())
    return node, vehicle, stop


def make_track(mission, stop_on=("service",), enter=True):
    node, vehicle, _ = mission
    trajectory = MinSnapConfig(keyframes=[Keyframe(x=10, y=0, z=-3, yaw=0, T=5)])
    mode = TrackMode()
    mode.initialize(
        node, vehicle, TrackParams(trajectory=trajectory, stop_on=list(stop_on), gps_timeout=1)
    )
    if enter:
        mode.on_enter()
    return mode


@pytest.mark.parametrize("tracking_started", [False, True])
def test_service_stop_overrides_pending_or_active_trajectory(mission, tracking_started):
    _, vehicle, _ = mission
    mode = make_track(mission)
    mode.on_update(0.1)
    future = mode.follower.planning[0]
    future.set_running_or_notify_cancel()
    if tracking_started:
        future.set_result(tracking.timed_build(mode.params.trajectory, np.array([0, 0, -3]), 0))
        mode.on_update(0.1)
    assert mode.stop_planner.latest is not None  # Prepared even while planning.
    response = mode.trigger.on_service(None, SimpleNamespace())
    assert response.success
    assert mode.stop_planner.engaged
    assert vehicle.publish_trajectory_setpoint.call_args.args[1][0] < 2
    mode.follower.on_update = Mock(side_effect=AssertionError("Tracking resumed after stop"))
    mode.on_update(0.1)
    assert mode.check_status() == "stop"
    assert mode.follower.planning is None
    if not tracking_started:
        future.set_result(tracking.timed_build(mode.params.trajectory, np.array([0, 0, -3]), 0))
        mode.on_update(0.1)  # A late planning result must not resume tracking.
    mode.on_exit()
    assert not mode.trigger.sources


def test_stop_mode_continues_braking_and_resets_for_next_mode(mission):
    _, vehicle, stop = mission
    mode = make_track(mission)
    mode.on_update(0.1)
    mode.trigger.on_service(None, SimpleNamespace())
    mode.on_exit()
    stop.on_enter()
    assert stop.planner is mode.stop_planner
    for _ in range(100):
        stop.on_update(0.1)
        position, velocity, _, _ = vehicle.publish_trajectory_setpoint.call_args.args
        vehicle.local_position.x, vehicle.local_position.y, vehicle.local_position.z = position
        vehicle.local_position.vx, vehicle.local_position.vy, vehicle.local_position.vz = velocity
        if stop.check_status() == "complete":
            break
    assert stop.check_status() == "complete"
    assert abs(vehicle.local_position.vx) < stop.params.stopped_speed
    assert vehicle.local_position.z == pytest.approx(-3, abs=0.01)
    stop.on_exit()
    assert mode.trigger.fired is None
    assert not stop.planner.engaged


@pytest.mark.parametrize("failure", ["fix_loss", "timeout", "no_fix_on_entry"])
def test_rtk_monitor_stops_shared_follower(mission, failure):
    node, vehicle, _ = mission
    mode = make_track(mission, stop_on=("rtk_loss",), enter=False)
    if failure != "no_fix_on_entry":
        mode.rtk.on_gps(SimpleNamespace(fix_type=RTK_FIXED))
    mode.on_enter()
    if failure == "fix_loss":
        mode.on_update(0.1)
        mode.rtk.on_gps(SimpleNamespace(fix_type=5))
    elif failure == "timeout":
        mode.on_update(0.1)
        node.get_clock.return_value.now.return_value.nanoseconds = 2_100_000_000
        mode.rtk.check()
    assert mode.stopping
    mode.follower.on_update = Mock(side_effect=AssertionError("RTK stop ignored"))
    mode.on_update(0.1)
    assert mode.check_status() == "stop"
    assert vehicle.publish_trajectory_setpoint.call_args.args[1][0] < 2
    mode.on_exit()
    assert not mode.rtk.watching
    assert not mode.trigger.sources


def test_healthy_rtk_tracks_and_disabled_service_cannot_stop_it(mission):
    _, _, _ = mission
    mode = make_track(mission, stop_on=("rtk_loss",), enter=False)
    mode.rtk.on_gps(SimpleNamespace(fix_type=RTK_FIXED))
    mode.on_enter()
    response = mode.trigger.on_service(None, SimpleNamespace())
    assert not response.success
    mode.on_update(0.1)
    assert mode.check_status() == "continue"
    assert mode.follower.planning is not None
    mode.on_exit()


def test_missing_stop_mode_is_reported_before_arming(monkeypatch, mission):
    monkeypatch.setattr(StopPlanner, "existing", classmethod(lambda cls, node: None))
    mode = make_track(mission, enter=False)
    with pytest.raises(ValueError, match="requires a StopMode"):
        mode.on_enter()
    assert not mode.trigger.sources
    mode.on_exit()


def test_stop_takes_priority_over_trajectory_completion(mission):
    mode = make_track(mission)
    mode.follower.check_status = lambda: "complete"
    mode.trigger.on_service(None, SimpleNamespace())
    assert mode.check_status() == "stop"
    mode.on_exit()


def test_incoming_mission_parameters_keep_stop_settings():
    from pathlib import Path

    path = Path(__file__).parents[1] / "missions" / "iarc_rtk_stop.yaml"
    mission = yaml.safe_load(path.read_text())
    params = TrackParams.model_validate(mission["modes"]["circle"]["params"])
    assert params.stop_on == ["service", "rtk_loss"]
    assert params.gps_topic == "spoof/vehicle_gps_position"
    assert mission["modes"]["circle"]["transitions"]["stop"] == "stop"
    assert "stop_on" not in tracking.TrackParams.model_fields


def make_search(mission, tmp_path, sources, use_sim_clock=False):
    node, vehicle, _ = mission
    vehicle.name = "uav_test"
    mode = SearchMode()
    mode.initialize(
        node,
        vehicle,
        SearchParams(
            controller={"type": "mpc", "max_speed": 6},
            stop_on=sources,
            use_sim_clock=use_sim_clock,
            output_path=str(tmp_path / "map.json"),
        ),
    )
    return mode


@pytest.mark.parametrize("sources", [[], ["service"]])
def test_search_failure_hands_braking_to_stop_mode(mission, tmp_path, sources):
    _, vehicle, stop = mission
    mode = make_search(mission, tmp_path, sources)
    mode.on_enter()
    try:
        mode.perception.status = PerceptionStatus("failed", "Camera unavailable")
        mode.on_update(0.1)
        assert mode.check_status() == "stop"
        assert mode.stop_planner.engaged
        assert 0 < vehicle.publish_trajectory_setpoint.call_args.args[1][0] < 2
        mode.perception.update = Mock(side_effect=AssertionError("Search resumed after failure"))
        mode.on_update(0.1)
        mode.perception.update.assert_not_called()
    finally:
        mode.on_exit()
    stop.on_enter()
    assert stop.planner is mode.stop_planner
    assert stop.planner.engaged
    stop.on_update(0.1)
    stop.on_exit()
    exported = json.loads((tmp_path / "map.json").read_text())
    assert not exported["search_complete"]
    assert "Camera unavailable" in exported["reason"]


def test_search_wait_brakes_without_latching_stop(mission, tmp_path):
    _, vehicle, _ = mission
    mode = make_search(mission, tmp_path, [])
    mode.on_enter()
    try:
        mode.on_update(0.1)
        assert mode.check_status() == "continue"
        assert not mode.stop_planner.engaged
        assert 0 < vehicle.publish_trajectory_setpoint.call_args.args[1][0] < 2
        vehicle.local_position.vx = 0
        mode.perception.status = PerceptionStatus("ready", "Synchronized frames available")
        mode.on_update(0.1)
        assert mode.follower.planning is not None
    finally:
        mode.on_exit()


@pytest.mark.parametrize("phase", ["waiting", "planning", "tracking"])
def test_search_service_stop_overrides_startup_planning_and_tracking(mission, tmp_path, phase):
    _, vehicle, _ = mission
    mode = make_search(mission, tmp_path, ["service"])
    mode.on_enter()
    try:
        if phase != "waiting":
            mode.perception.status = PerceptionStatus("ready", "Synchronized frames available")
            vehicle.local_position.vx = 0
        mode.on_update(0.1)
        if phase == "tracking":
            mode.follower.planning[0].set_result(
                tracking.timed_build(mode.follower.params.trajectory, np.array([0, 0, -3]), 0)
            )
            mode.on_update(0.1)
            assert mode.follower.controller.problem.status == "optimal"
        vehicle.local_position.vx = 2
        response = mode.trigger.on_service(None, SimpleNamespace())
        assert response.success
        mode.follower.on_update = Mock(side_effect=AssertionError("Survey resumed after stop"))
        mode.on_update(0.1)
        assert mode.check_status() == "stop"
        assert mode.follower.planning is None
        assert 0 < vehicle.publish_trajectory_setpoint.call_args.args[1][0] < 2
    finally:
        mode.on_exit()
    exported = json.loads((tmp_path / "map.json").read_text())
    assert not exported["search_complete"]
    assert "mpc_stop service" in exported["reason"]
    assert not mode.trigger.sources


@pytest.mark.parametrize("failure", ["fix_loss", "timeout", "no_fix_on_entry"])
def test_search_rtk_stop_preempts_missing_camera_and_clock(mission, tmp_path, failure):
    node, vehicle, _ = mission
    mode = make_search(mission, tmp_path, ["rtk_loss"], use_sim_clock=True)
    if failure != "no_fix_on_entry":
        mode.rtk.on_gps(SimpleNamespace(fix_type=RTK_FIXED))
    mode.on_enter()
    try:
        if failure == "fix_loss":
            mode.rtk.on_gps(SimpleNamespace(fix_type=5))
        elif failure == "timeout":
            node.get_clock.return_value.now.return_value.nanoseconds = 2_100_000_000
            mode.rtk.check()
        assert mode.check_status() == "stop"
        mode.perception.update = Mock(side_effect=AssertionError("Camera work delayed braking"))
        mode.on_update(0.1)
        assert mode.check_status() == "stop"
        assert 0 < vehicle.publish_trajectory_setpoint.call_args.args[1][0] < 2
        assert mode.stop_planner.controller.problem.status == "optimal"
        mode.perception.update.assert_not_called()
    finally:
        mode.on_exit()
    assert not mode.rtk.watching
    assert not mode.trigger.sources
    exported = json.loads((tmp_path / "map.json").read_text())
    assert not exported["search_complete"]
    assert "Search stopped:" in exported["reason"]


def test_search_mission_runs_without_spoof_gps_and_keeps_manual_stop(mission, tmp_path):
    from pathlib import Path

    path = Path(__file__).parents[1] / "missions" / "iarc_search.yaml"
    config = yaml.safe_load(path.read_text())
    params = SearchParams.model_validate(config["modes"]["search"]["params"])
    assert params.controller.type == "mpc"
    assert params.stop_on == ["service"]
    assert params.gps_topic is None
    assert config["modes"]["search"]["transitions"]["stop"] == "stop"
    assert config["modes"]["stop"]["mode"] == "iarc_flight.StopMode"
    assert config["modes"]["stop"]["transitions"]["complete"] == "land"
    mode = make_search(mission, tmp_path, params.stop_on)
    try:
        mode.on_enter()
        assert mode.rtk is None
        assert mode.check_status() == "continue"
        mode.trigger.on_service(None, SimpleNamespace())
        assert mode.check_status() == "stop"
    finally:
        mode.on_exit()


def test_search_slow_solve_holds_time_then_timeout_discards_late_result(mission, tmp_path):
    _, vehicle, stop = mission
    vehicle.local_position.vx = 0
    mode = make_search(mission, tmp_path, [])
    mode.on_enter()
    pending = mode.follower.planning[0]
    pending.set_running_or_notify_cancel()
    try:
        mode.perception.status = PerceptionStatus("ready", "Camera ready")
        for _ in range(3):
            mode.on_update(1)
        assert mode.check_status() == "continue"
        assert mode.follower.t == 0
        assert mode.follower.trajectory is None
        assert mode.follower.planning[0] is pending
        np.testing.assert_allclose(vehicle.publish_trajectory_setpoint.call_args.args[1], 0)
        mode.follower.plan_start -= mode.params.planning_timeout + 1
        mode.on_update(0.1)
        assert mode.check_status() == "stop"
        assert "planning timed out" in mode._reason
        assert mode.stop_planner.engaged
        assert mode.follower.planning is None
        # Future.cancel() cannot kill a running solve. Its late result must remain ignored.
        assert pending.running()
        pending.set_result((Mock(), 60.0))
        mode.follower.on_update = Mock(side_effect=AssertionError("Tracking resumed after timeout"))
        mode.on_update(0.1)
        mode.follower.on_update.assert_not_called()
        assert mode.follower.trajectory is None
    finally:
        mode.on_exit()
    stop.on_enter()
    stop.on_update(0.1)
    stop.on_exit()
