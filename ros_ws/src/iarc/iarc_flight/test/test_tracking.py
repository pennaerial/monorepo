from concurrent.futures import Future
from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np
import pytest
from iarc_flight import tracking
from iarc_flight.modes.track_mode import TrackMode
from iarc_flight.tracking import TrackParams, TrajectoryFollower
from iarc_flight.trajectories.circle import CircleConfig
from iarc_flight.trajectories.min_snap import Keyframe, MinSnapConfig


@pytest.fixture
def context(monkeypatch):
    executor = Mock()
    executor.submit.side_effect = lambda *args: Future()
    monkeypatch.setattr(tracking, "planner", lambda: executor)
    node = Mock()
    vehicle = SimpleNamespace(
        local_position=SimpleNamespace(x=1, y=2, z=-3, vx=0, vy=0, vz=0, heading=0),
        yaw=0,
        publish_trajectory_setpoint=Mock(),
    )
    return executor, node, vehicle


def config(x=4):
    return MinSnapConfig(keyframes=[Keyframe(x=x, y=2, z=-3, yaw=0, T=2)])


def test_existing_track_mode_holds_plans_tracks_and_completes(context):
    _, node, vehicle = context
    mode = TrackMode()
    mode.initialize(node, vehicle, TrackParams(trajectory=config()))
    mode.on_update(0.1)
    np.testing.assert_allclose(vehicle.publish_trajectory_setpoint.call_args.args[0], [1, 2, -3])
    assert mode.check_status() == "continue"
    future = mode.follower.planning[0]
    future.set_result(tracking.timed_build(config(), np.array([1, 2, -3]), 0))
    mode.on_update(0.1)
    mode.on_update(1)
    midpoint = vehicle.publish_trajectory_setpoint.call_args.args[0]
    assert 1 < midpoint[0] < 4
    mode.on_update(1)
    assert mode.check_status() == "complete"
    np.testing.assert_allclose(vehicle.publish_trajectory_setpoint.call_args.args[0], [4, 2, -3])
    mode.on_exit()


def test_cancel_discards_running_planning_result(context):
    _, node, vehicle = context
    follower = TrajectoryFollower()
    follower.initialize(node, vehicle, TrackParams(trajectory=config()))
    follower.on_update(0.1)
    pending = follower.planning[0]
    pending.set_running_or_notify_cancel()
    follower.cancel_planning()
    pending.set_result(tracking.timed_build(config(), np.array([1, 2, -3]), 0))
    assert follower.planning is None
    assert follower.trajectory is None


def test_circle_mission_still_uses_shared_follower(context):
    _, node, vehicle = context
    config = CircleConfig()
    mode = TrackMode()
    mode.initialize(node, vehicle, TrackParams(trajectory=config))
    mode.on_update(0.1)
    mode.follower.planning[0].set_result(tracking.timed_build(config, np.array([1, 2, -3]), 0))
    mode.on_update(0.1)
    mode.on_update(100.0)  # More than one default circle lap at the configured speeds.
    assert mode.check_status() == "complete"


def test_prepare_starts_one_solve_without_publishing_or_advancing(context):
    executor, node, vehicle = context
    follower = TrajectoryFollower()
    follower.initialize(node, vehicle, TrackParams(trajectory=config()))
    follower.prepare()
    follower.prepare()
    executor.submit.assert_called_once()
    vehicle.publish_trajectory_setpoint.assert_not_called()
    assert follower.t == 0
    assert follower.planning is not None
    follower.on_update(0.1)
    executor.submit.assert_called_once()


def test_mpc_publishes_full_predicted_setpoint(context):
    from iarc_flight.controllers.mpc import MPCConfig

    _, node, vehicle = context
    follower = TrajectoryFollower()
    follower.initialize(node, vehicle, TrackParams(trajectory=config(), controller=MPCConfig()))
    follower.prepare()
    follower.planning[0].set_result(tracking.timed_build(config(), np.array([1, 2, -3]), 0))
    follower.on_update(0.1)
    follower.on_update(1.0)
    position, velocity, acceleration, _ = vehicle.publish_trajectory_setpoint.call_args.args
    np.testing.assert_allclose(position, follower.controller.x.value[:3, 1])
    np.testing.assert_allclose(velocity, follower.controller.x.value[3:, 1])
    assert acceleration[0] > 0
    np.testing.assert_allclose(acceleration, follower.controller.u.value[:, 0])
