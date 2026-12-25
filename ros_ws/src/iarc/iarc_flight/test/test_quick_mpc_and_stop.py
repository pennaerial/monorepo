"""Tests for QuickMPCController, StopPlanner, and StopTrigger."""

from __future__ import annotations

from types import SimpleNamespace

import numpy as np
import pytest
from iarc_flight.controllers.base import DronePrediction
from iarc_flight.controllers.quick_mpc import QuickMPCConfig
from iarc_flight.trajectories.hold import Hold
from pydantic import ValidationError


class TestQuickMPC:
    # QuickMPCConfig only accepts fields DAQP implements (no silent ignored jerk_weight or h_min)
    @pytest.mark.parametrize("extra", [{"jerk_weight": 0.2}, {"h_min": 0.5}, {"bogus": 1}])
    def test_rejects_unsupported_fields(self, extra):
        with pytest.raises(ValidationError):
            QuickMPCConfig(**extra)

    # Accepts the Controller.step(..., drones=...) signature without raising TypeError
    def test_step_accepts_drones_kwarg_and_respects_limits(self):
        pytest.importorskip("daqp")
        c = QuickMPCConfig(max_tilt_deg=20.0, max_vertical_accel=2.0, max_speed=2.0).build()
        state = np.array([0.0, 0.0, -3.0, 0.0, 0.0, 0.0])
        far_goal = Hold(np.array([20.0, -20.0, -10.0]), 0.5)
        dummy_drone = DronePrediction(np.zeros((3, 21)), 0.0, 0.0, 0.0)
        sp = c.step(state, far_goal, 0.0, drones=[dummy_drone])
        a_xy_max = 9.81 * np.tan(np.deg2rad(20.0))
        assert np.all(np.abs(sp.acceleration[:2]) <= a_xy_max + 1e-4)
        assert abs(sp.acceleration[2]) <= 2.0 + 1e-4
        assert np.all(np.abs(sp.velocity) <= 2.0 + 1e-4)
        assert sp.yaw == pytest.approx(0.5)

    # Non-finite state falls back to the raw trajectory sample and sets failed=True
    def test_nan_state_falls_back(self):
        pytest.importorskip("daqp")
        c = QuickMPCConfig().build()
        hold = Hold(np.array([1.0, 2.0, -3.0]), 0.4)
        sp = c.step(np.full(6, np.nan), hold, 0.0)
        np.testing.assert_allclose(sp.position, [1.0, 2.0, -3.0])
        assert c.failed is True
        c.reset()
        assert c.failed is False


class TestStopRuntime:
    # StopPlanner brakes horizontal velocity to zero, latches hold_xy once slowed, and resets cleanly
    def test_stop_planner_brakes_and_latches_hold_xy(self):
        pytest.importorskip("daqp")
        pytest.importorskip("std_srvs")
        from iarc_flight.runtime.stop import StopMPCConfig, StopPlanner

        published = []
        lpos = SimpleNamespace(x=0.0, y=0.0, z=-3.0, vx=2.0, vy=0.0, vz=0.0, heading=0.3)
        vehicle = SimpleNamespace(
            yaw=0.3,
            local_position=lpos,
            publish_trajectory_setpoint=lambda p, v, a, y: published.append((p, v, a, y)),
        )
        planner = StopPlanner(vehicle, StopMPCConfig())
        planner.engage()
        assert planner.engaged and len(published) == 1
        assert planner.hold == (-3.0, 0.3)
        assert planner.hold_xy is None

        # Moving fast: brakes negative along x and holds z = -3.0
        sp = planner.step(np.array([1.0, 0.0, -3.0, 2.0, 0.0, 0.0]))
        assert sp.acceleration[0] < -1.0
        assert planner.hold_xy is None

        # Once horizontal speed drops below hold_speed, latches hold_xy
        planner.step(np.array([1.8, 0.1, -3.0, 0.1, 0.0, 0.0]))
        np.testing.assert_allclose(planner.hold_xy, [1.8, 0.1])

        planner.reset()
        assert not planner.engaged and planner.hold_xy is None

    # StopTrigger only fires for armed sources, logs once, and ignores duplicate fires
    def test_stop_trigger_sources(self):
        pytest.importorskip("std_srvs")
        from iarc_flight.runtime.stop import StopTrigger

        logs = []

        class _Node:
            def create_service(self, srv, name, cb):
                return SimpleNamespace(name=name, cb=cb)

            def get_logger(self):
                return SimpleNamespace(warning=logs.append)

        trigger = StopTrigger(_Node())
        trigger.arm(["service", "drone_loss"])
        assert trigger.fire("rtk_loss", "bad gps")[0] is False
        assert trigger.fired is None
        assert trigger.fire("drone_loss", "uav_1 silent")[0] is True
        assert trigger.fired == "uav_1 silent"
        assert trigger.fire("service", "second") == (True, "Already stopping")
        assert len(logs) == 1
        trigger.disarm()
        trigger.reset()
        assert trigger.fired is None
