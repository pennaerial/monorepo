"""Tests for cbf_mpc, the MPC with a control barrier function (CBF) on the floor.

The floor margin is h = -z - h_min (local NED, so z is negative above the takeoff point). Each
plan step must satisfy h[k+1] >= (1 - gamma_g) * h[k] - s[k] with slack s >= 0 costing rho * s,
which lets the drone approach the floor but only ever slower as it gets close.

The closed-loop tests fly a simulated drone whose acceleration lags the command by 80 ms (a
stand-in for PX4 and the motors, which the MPC does not model), integrated at 1 kHz.

No ROS needed, except test_mission_yaml_selects_cbf_mpc, which skips itself without it.
"""

from __future__ import annotations

import math

import numpy as np
import pytest

cp = pytest.importorskip("cvxpy")

from iarc_flight.controllers.cbf_mpc import CBFMPCConfig  # noqa: E402
from iarc_flight.controllers.mpc import MPCConfig  # noqa: E402
from iarc_flight.trajectories.base import Trajectory, TrajectoryPoint  # noqa: E402
from iarc_flight.trajectories.hold import Hold  # noqa: E402

# Reference position 0.1 m above the takeoff point, under the default 0.5 m floor
UNDER_FLOOR = np.array([0.0, 0.0, -0.1])


# A cbf_mpc controller, with any config fields overridden
def build(**overrides):
    return CBFMPCConfig(**overrides).build()


# State [x, y, z, vx, vy, vz] at a height above the takeoff point (z = -height)
def ned(height: float, x: float = 0.0, y: float = 0.0, vx=0.0, vy=0.0, vz=0.0) -> np.ndarray:
    return np.array([x, y, -height, vx, vy, vz], dtype=float)


# Heights of the last solved plan, steps 0..N
def planned_heights(controller) -> np.ndarray:
    return -np.asarray(controller.x.value)[2, :]


class LevelLine(Trajectory):
    """Constant velocity at a constant height, far from the floor."""

    # Fly at this height with this constant velocity
    def __init__(self, height: float = 3.0, vel=(1.5, 0.5, 0.0)) -> None:
        self.height, self.vel = height, np.asarray(vel, float)

    # Straight line from (0, 0, -height), yaw fixed at 0.25 rad
    def sample(self, t: float) -> TrajectoryPoint:
        p = self.vel * t + np.array([0.0, 0.0, -self.height])
        return TrajectoryPoint(p, self.vel.copy(), np.zeros(3), 0.25)

    # Never finishes
    def done(self, t: float) -> bool:
        return False


class Dive(Trajectory):
    """North at 1 m/s while the height goes 3 m -> 0.1 m -> 3 m over T seconds, like a min-snap
    overshoot or a keyframe placed too low."""

    # Dive from top to bottom and back over T seconds
    def __init__(self, T: float = 6.0, top: float = 3.0, bottom: float = 0.1) -> None:
        self.T, self.top, self.bottom = T, top, bottom

    # Cosine-shaped height while moving north at 1 m/s, then hold the end point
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

    # Done once the dive is over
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
    # Stand-in for problem.solve that always fails
    def fail(*args, **kwargs):
        raise cp.SolverError("forced failure")

    monkeypatch.setattr(controller.problem, "solve", fail)


class TestConfig:
    # gamma_g = floor_alpha * dt, so the braking rate in 1/s stays the same if dt changes
    def test_gamma_scales_with_dt(self):
        assert CBFMPCConfig(floor_alpha=3.0, dt=0.1).gamma_g == pytest.approx(0.3)
        assert CBFMPCConfig(floor_alpha=3.0, dt=0.05).gamma_g == pytest.approx(0.15)

    # gamma_g must be in (0, 1]: at 0 the drone could never descend toward the floor, above 1 it
    # could cross it
    @pytest.mark.parametrize("alpha", [0.0, -1.0, 11.0])
    def test_rejects_gamma_outside_0_1(self, alpha):
        from pydantic import ValidationError

        with pytest.raises(ValidationError):
            CBFMPCConfig(floor_alpha=alpha)

    # A typo like "hmin: 1.0" in a mission must fail at load, not fly with the default floor
    def test_rejects_misspelled_keys(self):
        from pydantic import ValidationError

        with pytest.raises(ValidationError):
            CBFMPCConfig(hmin=1.0)

    # "type: cbf_mpc" in a mission's controller block builds this controller with its settings
    def test_mission_yaml_selects_cbf_mpc(self):
        pytest.importorskip("rclpy")
        pytest.importorskip("uav")
        from iarc_flight.modes.track_mode import TrackParams

        params = TrackParams.model_validate(
            {"trajectory": {"type": "circle"}, "controller": {"type": "cbf_mpc", "h_min": 1.0}}
        )
        assert isinstance(params.controller, CBFMPCConfig)
        assert params.controller.h_min == 1.0


class TestProblem:
    # The floor rule is linear, so the problem stays a QP. DPP means CVXPY compiles it once instead
    # of on every solve
    def test_still_a_dpp_qp(self):
        problem = build().problem
        assert problem.is_qp()
        assert problem.is_dpp()

    # cbf_mpc solves with Clarabel, which handles the slack better; the plain MPC still uses OSQP
    def test_solver(self):
        assert build().solver == cp.CLARABEL
        assert MPCConfig().build().solver == cp.OSQP  # the plain MPC is unchanged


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
    # Well above the floor the barrier is inactive, so the setpoint matches the plain MPC's
    def test_no_effect_far_from_the_floor(self, state):
        a = build().step(state, LevelLine(), 0.0)
        b = MPCConfig().build().step(state, LevelLine(), 0.0)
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
        assert np.sum(c.s_g.value) > 1e-3


class TestFallback:
    # The plain MPC falls back to the raw reference, which can be under the floor. cbf_mpc holds
    # the last finite position it was given instead, never lower than h_min

    # A failed solve holds the current position with zero velocity, not the raw reference
    def test_solver_error_holds_position(self, monkeypatch):
        c = build()
        break_solver(c, monkeypatch)
        sp = c.step(ned(2.0, x=1.0, y=2.0, vx=1.0), Hold(np.array([5.0, 5.0, -0.1]), 0.7), 0.0)
        np.testing.assert_allclose(sp.position, [1.0, 2.0, -2.0])
        np.testing.assert_allclose(sp.velocity, 0.0)
        np.testing.assert_allclose(sp.acceleration, 0.0)
        assert sp.yaw == pytest.approx(0.7)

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

    # With no finite position yet, it holds the reference raised to h_min. The warm-up solve's fake
    # zero state must not count as a real position
    def test_nan_state_before_any_solve_uses_clamped_reference(self):
        c = build()
        sp = c.step(np.full(6, np.nan), Hold(np.array([1.0, 1.0, -0.1]), 0.0), 0.0)
        np.testing.assert_allclose(sp.position, [1.0, 1.0, -c.c.h_min])


class TestClosedLoop:
    # Control case: the plain MPC follows the dive below 0.3 m, so the dive really tests the
    # barrier
    def test_plain_mpc_goes_under_the_floor(self):
        heights, _ = simulate(MPCConfig().build(), Dive())
        assert heights.min() < 0.3

    # Closed loop with an 80 ms lag: the drone stays above h_min through the dive, then catches up
    # with the reference and stops
    def test_dive_stays_above_the_floor_then_rejoins(self):
        traj = Dive()
        heights, final = simulate(build(), traj)
        assert heights.min() >= 0.5 - 0.02, f"lowest {heights.min():.3f} m"
        assert np.linalg.norm(final[:3] - traj.sample(traj.T).position) < 0.1
        assert np.linalg.norm(final[3:]) < 0.1

    # Far from the floor, a whole flight is the same as with the plain MPC
    def test_level_flight_matches_plain_mpc(self):
        _, a = simulate(build(), LevelLine(), duration=4.0)
        _, b = simulate(MPCConfig().build(), LevelLine(), duration=4.0)
        np.testing.assert_allclose(a, b, atol=5e-3)
