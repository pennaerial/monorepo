"""Tests for controllers/mpc.py, the unified linear MPC with optional floor and drone CBFs.

The floor margin is h = -z - h_min (local NED, so z is negative above the takeoff point). Each
plan step must satisfy h[k+1] >= (1 - gamma_g) * h[k] - s[k] with slack s >= 0 costing rho * s,
which lets the drone approach the floor but only ever slower as it gets close.

Other drones come in through step(..., drones=[...]), one DronePrediction per drone in our local
NED: (3, N+1) predicted positions plus how far off they may be. Each gets a flat wall per plan
step and the same rule, with slack s_d.

The closed-loop tests fly a simulated drone whose acceleration lags the command by 80 ms (a
stand-in for PX4 and the motors, which the MPC does not model), integrated at 1 kHz.

No ROS needed, except test_mission_yaml_selects_mpc, which skips itself without it.
"""

from __future__ import annotations

import math

import numpy as np
import pytest

cp = pytest.importorskip("cvxpy")

from iarc_flight.controllers.base import DronePrediction  # noqa: E402
from iarc_flight.controllers.mpc import (  # noqa: E402
    PARKED_C,
    MPCConfig,
    linearize_drone_cbf,
)
from iarc_flight.runtime.drone_tracker import predict_constant_velocity  # noqa: E402
from iarc_flight.trajectories.base import Trajectory, TrajectoryPoint  # noqa: E402
from iarc_flight.trajectories.hold import Hold  # noqa: E402

# Reference position 0.1 m above the takeoff point, under the default 0.5 m floor
UNDER_FLOOR = np.array([0.0, 0.0, -0.1])


# An MPC controller, with any config fields overridden
def build(**overrides):
    return MPCConfig(**overrides).build()


# Plain MPC with barriers disabled, matching MPCConfig's tracking weights
def plain_mpc():
    return build(h_min=None, max_drones=0)


# State [x, y, z, vx, vy, vz] at a height above the takeoff point (z = -height)
def ned(height: float, x: float = 0.0, y: float = 0.0, vx=0.0, vy=0.0, vz=0.0) -> np.ndarray:
    return np.array([x, y, -height, vx, vy, vz], dtype=float)


# Heights of the last solved plan, steps 0..N
def planned_heights(controller) -> np.ndarray:
    return -np.asarray(controller.x.value)[2, :]


class LevelLine(Trajectory):
    """Constant velocity at a constant height, far from the floor."""

    def __init__(self, height: float = 3.0, vel=(1.5, 0.5, 0.0)) -> None:
        self.height, self.vel = height, np.asarray(vel, float)

    def sample(self, t: float) -> TrajectoryPoint:
        p = self.vel * t + np.array([0.0, 0.0, -self.height])
        return TrajectoryPoint(p, self.vel.copy(), np.zeros(3), 0.25)

    def done(self, t: float) -> bool:
        return False


class Dive(Trajectory):
    """North at 1 m/s while the height goes 3 m -> 0.1 m -> 3 m over T seconds, like a min-snap
    overshoot or a keyframe placed too low."""

    def __init__(self, T: float = 6.0, top: float = 3.0, bottom: float = 0.1) -> None:
        self.T, self.top, self.bottom = T, top, bottom

    def sample(self, t: float) -> TrajectoryPoint:
        t = min(max(t, 0.0), self.T)
        w, amp = 2 * math.pi / self.T, 0.5 * (self.top - self.bottom)
        h = self.bottom + amp * (1 + math.cos(w * t))
        hd = -amp * w * math.sin(w * t)
        hdd = -amp * w * w * math.cos(w * t)
        moving = 1.0 if t < self.T else 0.0
        return TrajectoryPoint(
            np.array([t, 0.0, -h]), np.array([moving, 0.0, -hd]), np.array([0.0, 0.0, -hdd]), 0.0
        )

    def done(self, t: float) -> bool:
        return t >= self.T


# Fly the controller in closed loop; returns (height every 1 ms, final state)
def simulate(controller, trajectory, duration=8.0, start_height=3.0, tau=0.08, sim_dt=1e-3):
    dt = controller.c.dt
    p, v, a = np.array([0.0, 0.0, -start_height]), np.zeros(3), np.zeros(3)
    heights = []
    for i in range(int(round(duration / dt))):
        sp = controller.step(np.concatenate([p, v]), trajectory, i * dt)
        for _ in range(int(round(dt / sim_dt))):
            a += (np.asarray(sp.acceleration, float) - a) * sim_dt / tau
            v += a * sim_dt
            p += v * sim_dt
            heights.append(-p[2])
    return np.array(heights), np.concatenate([p, v])


# Make every solve on this controller raise SolverError
def break_solver(controller, monkeypatch):
    def fail(*args, **kwargs):
        raise cp.SolverError("forced failure")

    monkeypatch.setattr(controller.problem, "solve", fail)


class TestConfig:
    # gamma_g = floor_alpha * dt, so the braking rate in 1/s stays the same if dt changes
    def test_gamma_scales_with_dt(self):
        assert MPCConfig(floor_alpha=3.0, dt=0.1).gamma_g == pytest.approx(0.3)
        assert MPCConfig(floor_alpha=3.0, dt=0.05).gamma_g == pytest.approx(0.15)

    # gamma_g must be in (0, 1]: at 0 the drone could never descend toward the floor, above 1 it
    # could cross it
    @pytest.mark.parametrize("alpha", [0.0, -1.0, 11.0])
    def test_rejects_gamma_outside_0_1(self, alpha):
        from pydantic import ValidationError

        with pytest.raises(ValidationError):
            MPCConfig(floor_alpha=alpha)

    # A typo like "hmin: 1.0" in a mission must fail at load, not fly with the default floor
    def test_rejects_misspelled_keys(self):
        from pydantic import ValidationError

        with pytest.raises(ValidationError):
            MPCConfig(hmin=1.0)

    # horizon=1 with jerk_weight > 0 still builds and solves cleanly (no empty cp.diff)
    def test_horizon_one_with_jerk_weight(self):
        c = build(horizon=1, jerk_weight=0.5)
        sp = c.step(ned(3.0), LevelLine(), 0.0)
        assert c.problem.status == "optimal"
        assert np.all(np.isfinite(sp.position))

    # StopMPCConfig keeps QuickMPCConfig's bounds on horizon, max_speed and accel_weight
    def test_stop_mpc_config_preserves_bounds(self):
        pytest.importorskip("std_srvs")
        from iarc_flight.runtime.stop import StopMPCConfig
        from pydantic import ValidationError

        for bad in ({"horizon": 0}, {"max_speed": -1.0}, {"accel_weight": -0.1}):
            with pytest.raises(ValidationError):
                StopMPCConfig(**bad)

    # reset() clears per-run memory so re-entering TrackMode starts clean
    def test_reset_clears_per_run_state(self):
        c = build()
        c.step(ned(3.0, vx=1.0), LevelLine(), 0.0)
        assert c.plan is not None and c._last_pos is not None and c.failed is False
        c.reset()
        np.testing.assert_array_equal(c.u_prev.value, np.zeros(3))
        assert c._last_pos is None and c.plan is None and c.failed is False
        assert c.slack_used == 0.0

    # A failed solve clears u_prev and sets failed=True so TrackMode won't advance or complete
    def test_fallback_clears_u_prev(self, monkeypatch):
        c = build()
        c.step(ned(3.0, vx=1.0), LevelLine(vel=(2.0, 0.0, 0.0)), 0.0)
        assert np.linalg.norm(c.u_prev.value) > 0.0
        break_solver(c, monkeypatch)
        c.step(ned(3.0, vx=1.0), LevelLine(vel=(2.0, 0.0, 0.0)), 0.1)
        np.testing.assert_array_equal(c.u_prev.value, np.zeros(3))
        assert c.failed is True

    # "type: mpc" in a mission's controller block builds this controller with its settings
    def test_mission_yaml_selects_mpc(self):
        pytest.importorskip("rclpy")
        pytest.importorskip("uav")
        from iarc_flight.modes.track_mode import TrackParams

        params = TrackParams.model_validate(
            {"trajectory": {"type": "circle"}, "controller": {"type": "mpc", "h_min": 1.0}}
        )
        assert isinstance(params.controller, MPCConfig)
        assert params.controller.h_min == 1.0


class TestProblem:
    # The floor rule and the drone walls are linear, so the problem stays a QP. DPP means CVXPY
    # compiles it once instead of on every solve
    def test_still_a_dpp_qp(self):
        for c in (build(), plain_mpc()):
            assert c.problem.is_qp()
            assert c.problem.is_dpp()

    # Uses Clarabel consistently and exposes the planned (3, N+1) positions after a good solve
    def test_solver_and_plan_exposure(self):
        c = build()
        assert c.solver == cp.CLARABEL
        assert c.plan is None  # warmup does not leak a fake zero plan
        c.step(ned(3.0), LevelLine(), 0.0)
        assert c.plan is not None
        assert c.plan.shape == (3, c.c.horizon + 1)
        np.testing.assert_allclose(c.plan[:, 0], [0.0, 0.0, -3.0], atol=1e-4)
        assert c.slack_used < 1e-5

    # Barriers can each be disabled independently via h_min=None and max_drones=0
    def test_barriers_can_be_disabled(self):
        c = plain_mpc()
        assert c.s_g is None and c.s_d is None and c.n_d == [] and c.c_d == []
        assert not c.c.supports_avoidance


class TestFloorBarrier:
    # With the reference under the floor, every step of the plan follows the CBF rule without slack
    # and stays above h_min (vz > 0 is descending in NED)
    @pytest.mark.parametrize("height,vz", [(3.0, 0.0), (1.0, 0.0), (0.6, 0.0), (2.0, 1.0)])
    def test_plan_obeys_the_rule(self, height, vz):
        c = build()
        c.step(ned(height, vz=vz), Hold(UNDER_FLOOR, 0.0), 0.0)
        assert c.problem.status == "optimal"
        h = planned_heights(c) - c.c.h_min
        assert np.all(h[1:] >= (1 - c.c.gamma_g) * h[:-1] - 1e-5)
        assert np.all(h >= -1e-5)
        assert np.max(c.s_g.value) < 1e-5

    # A higher h_min from the config raises the floor the whole plan stays above
    def test_h_min_from_config(self):
        c = build(h_min=1.5)
        c.step(ned(3.0), Hold(UNDER_FLOOR, 0.0), 0.0)
        assert np.all(planned_heights(c) >= 1.5 - 1e-5)

    @pytest.mark.parametrize(
        "state", [ned(3.0), ned(2.8, x=0.3, y=-0.2, vx=1.0, vz=0.3)], ids=["hover", "moving"]
    )
    # Well above the floor the barrier is inactive, so the setpoint matches plain MPC
    def test_no_effect_far_from_the_floor(self, state):
        a = build().step(state, LevelLine(), 0.0)
        b = plain_mpc().step(state, LevelLine(), 0.0)
        np.testing.assert_allclose(a.position, b.position, atol=1e-3)
        np.testing.assert_allclose(a.velocity, b.velocity, atol=1e-3)
        np.testing.assert_allclose(a.acceleration, b.acceleration, atol=1e-2)

    # Starting at rest below h_min, no plan can obey the rule. The slack keeps the problem feasible
    # and the drone climbs, within its vertical acceleration limit
    def test_below_the_floor_climbs_using_slack(self):
        c = build()
        sp = c.step(ned(0.2), Hold(np.array([0.0, 0.0, -0.2]), 0.0), 0.0)
        assert c.problem.status in ("optimal", "optimal_inaccurate")
        assert -c.c.max_vertical_accel - 1e-6 <= sp.acceleration[2] < 0  # negative z is up
        assert c.slack_used > 1e-3


class TestFallback:
    # A failed solve holds the current position with zero velocity, never below h_min, and clears
    # plan so callers don't broadcast a stale plan
    def test_solver_error_holds_position(self, monkeypatch):
        c = build()
        break_solver(c, monkeypatch)
        sp = c.step(ned(2.0, x=1.0, y=2.0, vx=1.0), Hold(np.array([5.0, 5.0, -0.1]), 0.7), 0.0)
        np.testing.assert_allclose(sp.position, [1.0, 2.0, -2.0])
        np.testing.assert_allclose(sp.velocity, 0.0)
        np.testing.assert_allclose(sp.acceleration, 0.0)
        assert sp.yaw == pytest.approx(0.7)
        assert c.plan is None

    # The held position is raised to h_min if the drone was below it
    def test_hold_is_never_below_the_floor(self, monkeypatch):
        c = build()
        break_solver(c, monkeypatch)
        sp = c.step(ned(0.2), Hold(UNDER_FLOOR, 0.0), 0.0)
        assert -sp.position[2] == pytest.approx(c.c.h_min)

    # A NaN state can't be solved, so the drone holds the last finite position it was given
    def test_nan_state_holds_last_good_position(self):
        c = build()
        c.step(ned(2.0, x=3.0, y=-1.0), Hold(UNDER_FLOOR, 0.0), 0.0)
        sp = c.step(np.full(6, np.nan), Hold(UNDER_FLOOR, 0.0), 0.1)
        np.testing.assert_allclose(sp.position, [3.0, -1.0, -2.0])
        assert c.plan is None

    # With no finite position yet, it holds the reference raised to h_min. The warm-up solve's fake
    # zero state must not count as a real position
    def test_nan_state_before_any_solve_uses_clamped_reference(self):
        c = build()
        sp = c.step(np.full(6, np.nan), Hold(np.array([1.0, 1.0, -0.1]), 0.0), 0.0)
        np.testing.assert_allclose(sp.position, [1.0, 1.0, -c.c.h_min])


class TestClosedLoop:
    # Control case: without the floor barrier, the drone follows the dive below 0.3 m
    def test_plain_mpc_goes_under_the_floor(self):
        heights, _ = simulate(plain_mpc(), Dive())
        assert heights.min() < 0.3

    # Closed loop with an 80 ms lag: the drone stays above h_min through the dive, then catches up
    # with the reference and stops
    def test_dive_stays_above_the_floor_then_rejoins(self):
        traj = Dive()
        heights, final = simulate(build(), traj)
        assert heights.min() >= 0.5 - 0.02, f"lowest {heights.min():.3f} m"
        assert np.linalg.norm(final[:3] - traj.sample(traj.T).position) < 0.1
        assert np.linalg.norm(final[3:]) < 0.1

    # Far from the floor, a whole flight is the same as without barriers
    def test_level_flight_matches_plain_mpc(self):
        _, a = simulate(build(), LevelLine(), duration=4.0)
        _, b = simulate(plain_mpc(), LevelLine(), duration=4.0)
        np.testing.assert_allclose(a, b, atol=5e-3)


# Position and velocity at t of a drone flying east that crosses (4, 0, -2) at t = 4 s
def crossing_drone(t: float) -> tuple[np.ndarray, np.ndarray]:
    w = np.array([0.0, 1.0, 0.0])
    return np.array([4.0, -4.0, -2.0]) + w * t, w


# Position and velocity at t of a drone hovering at (4, 0, -2), on our path
def parked_drone(t: float) -> tuple[np.ndarray, np.ndarray]:
    return np.array([4.0, 0.0, -2.0]), np.zeros(3)


# Fly north at 1 m/s past other (crossing_drone by default); returns (distance, position) every 1 ms
def simulate_crossing(
    controller, avoid=True, other=crossing_drone, duration=10.0, tau=0.08, sim_dt=1e-3
):
    dt, n = controller.c.dt, controller.c.horizon
    traj = LevelLine(height=2.0, vel=(1.0, 0.0, 0.0))
    p, v, a = np.array([0.0, 0.0, -2.0]), np.zeros(3), np.zeros(3)
    dist, path = [], []
    for i in range(int(round(duration / dt))):
        t = i * dt
        q, w = other(t)
        drones = [prediction(predict_constant_velocity(q, w, dt, n))] if avoid else []
        sp = controller.step(np.concatenate([p, v]), traj, t, drones=drones)
        for k in range(int(round(dt / sim_dt))):
            a += (np.asarray(sp.acceleration, float) - a) * sim_dt / tau
            v += a * sim_dt
            p += v * sim_dt
            dist.append(np.linalg.norm(p - other(t + (k + 1) * sim_dt)[0]))
            path.append(p.copy())
    return np.array(dist), np.array(path)


# DronePrediction for predicted positions q, exact and fresh unless errors or age are given
def prediction(q, err_h=0.0, err_v=0.0, age=0.0) -> DronePrediction:
    return DronePrediction(np.asarray(q, dtype=float), err_h, err_v, age)


# Prediction for a drone hovering at position, over the default 2 s horizon
def parked(position, **errors) -> DronePrediction:
    return prediction(predict_constant_velocity(position, [0.0, 0.0, 0.0], 0.1, 20), **errors)


class TestDroneConfig:
    # gamma_d = drone_alpha * dt, like gamma_g for the floor
    def test_gamma_scales_with_dt(self):
        assert MPCConfig(drone_alpha=3.0, dt=0.05).gamma_d == pytest.approx(0.15)

    # Same (0, 1] limit as the floor's gamma_g
    @pytest.mark.parametrize("alpha", [0.0, -1.0, 11.0])
    def test_rejects_gamma_outside_0_1(self, alpha):
        from pydantic import ValidationError

        with pytest.raises(ValidationError):
            MPCConfig(drone_alpha=alpha)

    # rotation_angle must be 0 to 45 degrees
    @pytest.mark.parametrize("angle", [-0.1, 1.0])
    def test_rejects_rotation_outside_0_to_45_degrees(self, angle):
        from pydantic import ValidationError

        with pytest.raises(ValidationError):
            MPCConfig(rotation_angle=angle)


class TestDroneWalls:
    # Column k is the drone's position k * dt from now, assuming it keeps its velocity
    def test_constant_velocity_prediction(self):
        q = predict_constant_velocity([1.0, 2.0, -3.0], [0.5, 0.0, -1.0], 0.1, 20)
        assert q.shape == (3, 21)
        np.testing.assert_allclose(q[:, 0], [1.0, 2.0, -3.0])
        np.testing.assert_allclose(q[:, 20], [2.0, 2.0, -5.0])

    # Each flat wall stands in for the d_safe ball around the other drone
    def test_wall_is_never_less_strict_than_the_ball(self):
        rng = np.random.default_rng(0)
        p_nom, q = rng.normal(size=(3, 21)) * 3, rng.normal(size=(3, 21)) * 3
        n, c = linearize_drone_cbf(p_nom, prediction(q), p_nom[:, 0], 1.0)
        np.testing.assert_allclose(np.linalg.norm(n, axis=0), 1.0)
        for p in rng.normal(size=(200, 3, 21)) * 3:
            assert np.all(np.sum(n * p, axis=0) - c <= np.linalg.norm(p - q, axis=0) - 1.0 + 1e-9)
        np.testing.assert_allclose(
            np.sum(n * p_nom, axis=0) - c, np.linalg.norm(p_nom - q, axis=0) - 1.0
        )

    # If the plan sits exactly on the other drone, the wall faces our current position instead
    def test_plan_on_the_other_drone_faces_our_position(self):
        q = np.zeros((3, 21))
        n, _ = linearize_drone_cbf(q.copy(), prediction(q), np.array([0.0, 2.0, 0.0]), 1.0)
        np.testing.assert_allclose(n, np.tile([[0.0], [1.0], [0.0]], 21))

    # Plan and current position both on the other drone: still gives a finite unit wall
    def test_on_top_of_the_other_drone_still_gives_a_wall(self):
        q = np.zeros((3, 21))
        n, c = linearize_drone_cbf(q.copy(), prediction(q), np.zeros(3), 1.0)
        assert np.all(np.isfinite(n)) and np.all(np.isfinite(c))
        np.testing.assert_allclose(np.linalg.norm(n, axis=0), 1.0)

    # Right-hand rule: facing a drone to the north, the wall leans east (our right) by the angle
    def test_rotation_leans_the_wall_to_our_right(self):
        p, q = np.zeros((3, 21)), np.tile([[3.0], [0.0], [0.0]], 21)
        n, _ = linearize_drone_cbf(p, prediction(q), np.zeros(3), 1.0, rotation=0.3)
        np.testing.assert_allclose(n, np.tile([[-math.cos(0.3)], [math.sin(0.3)], [0.0]], 21))

    # A drone straight above has no "right" side, so its wall is not turned
    def test_drone_straight_above_is_not_turned(self):
        p, q = np.zeros((3, 21)), np.tile([[0.0], [0.0], [-3.0]], 21)
        n, _ = linearize_drone_cbf(p, prediction(q), np.zeros(3), 1.0, rotation=0.3)
        np.testing.assert_allclose(n, np.tile([[0.0], [0.0], [1.0]], 21))

    # A turned wall is still a unit normal, so a plan behind it is still d_safe from the drone
    def test_turned_wall_is_still_safe(self):
        rng = np.random.default_rng(1)
        p_nom, q = rng.normal(size=(3, 21)) * 3, rng.normal(size=(3, 21)) * 3
        n, c = linearize_drone_cbf(p_nom, prediction(q), p_nom[:, 0], 1.0, rotation=0.785)
        for p in rng.normal(size=(200, 3, 21)) * 3:
            assert np.all(np.sum(n * p, axis=0) - c <= np.linalg.norm(p - q, axis=0) - 1.0 + 1e-9)

    # A sideways wall moves out by u_h, an overhead one by u_v
    def test_margin_by_wall_direction(self):
        p, age = np.zeros((3, 21)), 0.2
        ahead, above = np.tile([[3.0], [0.0], [0.0]], 21), np.tile([[0.0], [0.0], [-3.0]], 21)
        u_h, u_v = 2.0 * 0.1 + 0.5 * age**2 * 5.0, 2.0 * 0.3 + 0.5 * age**2 * 3.0
        for q, u in ((ahead, u_h), (above, u_v)):
            _, exact = linearize_drone_cbf(p, prediction(q), np.zeros(3), 1.0)
            unsure = prediction(q, err_h=0.1, err_v=0.3, age=age)
            _, c = linearize_drone_cbf(
                p, unsure, np.zeros(3), 1.0, gps_error_scale=2.0, max_accel=(5.0, 3.0)
            )
            np.testing.assert_allclose(c - exact, u)

    # The margin covers the whole uncertainty ellipsoid
    def test_margin_keeps_d_safe_from_anywhere_in_the_ellipsoid(self):
        rng = np.random.default_rng(2)
        p_nom, q = rng.normal(size=(3, 21)) * 3, rng.normal(size=(3, 21)) * 3
        unsure = prediction(q, err_h=0.2, err_v=0.4, age=0.3)
        n, c = linearize_drone_cbf(
            p_nom, unsure, p_nom[:, 0], 1.0, rotation=0.5, gps_error_scale=2.0, max_accel=(5.0, 3.0)
        )
        u = np.array([[1.0], [1.0], [0.0]]) * (2.0 * 0.2 + 0.5 * 0.3**2 * 5.0)
        u[2] = 2.0 * 0.4 + 0.5 * 0.3**2 * 3.0
        for p in rng.normal(size=(200, 3, 21)) * 3:
            e = rng.normal(size=(3, 21))
            e = u * e / np.linalg.norm(e, axis=0)
            gap = np.linalg.norm(p - q - e, axis=0) - 1.0
            assert np.all(np.sum(n * p, axis=0) - c <= gap + 1e-9)


class TestDroneBarrier:
    # The problem has max_drones wall slots, each with its own row of nonnegative slack
    def test_problem_has_a_slot_per_drone(self):
        c = build(max_drones=2)
        assert len(c.n_d) == len(c.c_d) == 2
        assert c.s_d.shape == (2, c.c.horizon)
        assert c.s_d.is_nonneg()

    # Slots without a drone are parked (n = 0, c = PARKED_C) so they never bind
    def test_unused_slots_are_parked(self):
        c = build()
        three = [parked([10.0, y, -3.0]) for y in (-2.0, 0.0, 2.0)]
        c.step(ned(3.0), LevelLine(), 0.0, drones=three)
        c.step(ned(3.0), LevelLine(), 0.1, drones=three[:1])
        for n, cc in zip(c.n_d[1:], c.c_d[1:]):
            np.testing.assert_allclose(n.value, 0.0)
            np.testing.assert_allclose(cc.value, PARKED_C)

    # A drone 40 m away doesn't change the setpoint
    def test_distant_drone_changes_nothing(self):
        far = parked([30.0, 30.0, -3.0])
        a = build().step(ned(3.0), LevelLine(), 0.0, drones=[far])
        b = build().step(ned(3.0), LevelLine(), 0.0)
        np.testing.assert_allclose(a.position, b.position, atol=1e-3)
        np.testing.assert_allclose(a.acceleration, b.acceleration, atol=1e-2)

    # With a drone hovering 3 m ahead on our path, every planned position stays d_safe from it
    @pytest.mark.parametrize("err_h", [0.0, 0.2])
    def test_plan_stays_d_safe_from_a_drone_ahead(self, err_h):
        c = build()
        q = parked([3.0, 0.0, -3.0], err_h=err_h)
        c.step(ned(3.0, vx=1.0), LevelLine(height=3.0, vel=(1.0, 0.0, 0.0)), 0.0, drones=[q])
        assert c.problem.status == "optimal"
        clear = c.c.d_safe + c.c.gps_error_scale * err_h
        assert np.all(np.linalg.norm(c.x.value[0:3, :] - q.q, axis=0) >= clear - 1e-4)
        assert np.max(c.s_d.value) < 1e-5

    # The reference runs through a hovering drone. With no previous plan, the walls face our
    # position, not the reference beyond the drone
    def test_goal_behind_a_parked_drone(self):
        c, s = build(), np.array([0.0, 0.0, -2.0, 1.0, 0.0, 0.0])
        q = parked([2.0, 0.0, -2.0])
        closest = np.inf
        for _ in range(60):
            sp = c.step(s, Hold(np.array([4.0, 0.0, -2.0]), 0.0), 0.0, drones=[q])
            s = np.concatenate([sp.position, sp.velocity])
            closest = min(closest, float(np.linalg.norm(s[:3] - q.q[:, 0])))
        assert closest >= 1.0 - 0.02, f"closest {closest:.3f} m"


class TestCrossingDrone:
    # Control case: ignoring the crossing drone, they nearly collide
    def test_without_avoidance_they_collide(self):
        dist, _ = simulate_crossing(build(), avoid=False)
        assert dist.min() < 0.3

    # Closed loop with an 80 ms lag: the drones stay apart and ours rejoins its reference
    def test_keeps_d_safe_then_rejoins(self):
        dist, path = simulate_crossing(build())
        assert dist.min() >= 1.0 - 0.02, f"closest {dist.min():.3f} m"
        assert np.linalg.norm(path[-1] - np.array([10.0, 0.0, -2.0])) < 0.3

    # jerk_weight smooths the dodge while still keeping d_safe
    def test_jerk_weight_smooths_the_dodge(self):
        _, rough = simulate_crossing(build(jerk_weight=0.0))
        dist, smooth = simulate_crossing(build())
        jerk = [
            np.linalg.norm(np.diff(p[::10], n=3, axis=0), axis=1).max() for p in (rough, smooth)
        ]
        assert dist.min() >= 1.0 - 0.02, f"closest {dist.min():.3f} m"
        assert jerk[1] < 0.75 * jerk[0]

    # Right-hand rule in closed loop: a parked drone is passed on our right at d_safe / cos(rot)
    def test_rotation_passes_a_parked_drone_on_the_right(self):
        dist, path = simulate_crossing(build(d_safe=1.5, rotation_angle=0.5), other=parked_drone)
        assert dist.min() == pytest.approx(1.5 / math.cos(0.5), abs=0.05)
        assert path[np.argmin(dist), 1] > 0.5
        assert np.linalg.norm(path[-1] - np.array([10.0, 0.0, -2.0])) < 0.3
