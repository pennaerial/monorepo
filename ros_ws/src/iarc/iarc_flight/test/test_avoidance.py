"""Tests for path-clock slowdown, plan sharing, priority, and closed-loop multi-drone avoidance."""

from __future__ import annotations

import numpy as np
import pytest

pytest.importorskip("cvxpy")

from avoidance_sim import Drone, run  # noqa: E402
from iarc_flight.controllers.base import DronePrediction  # noqa: E402
from iarc_flight.controllers.mpc import MPCConfig  # noqa: E402
from iarc_flight.runtime.path_clock import (  # noqa: E402
    AvoidConfig,
    PathClock,
    backup_drones,
    default_clearance,
)
from iarc_flight.trajectories.circle import CircleConfig  # noqa: E402
from iarc_flight.trajectories.figure_eight import FigureEightConfig  # noqa: E402
from pydantic import ValidationError  # noqa: E402

# MPC config tuned for slowdown-first avoidance: backup CBF at d_safe=1.0 stays dormant while
# PathClock holds clearance=1.8 m.
AVOID_MPC = MPCConfig(
    max_speed=5.0,
    d_safe=1.0,
    drone_alpha=4.0,
    rotation_angle=0.3,
    accel_weight=0.5,
    jerk_weight=0.0,
)
AVOID_CFG = AvoidConfig(clearance=1.8)


def pred(points_2d: np.ndarray, err_h: float = 0.0, age: float = 0.0, yields: bool = False):
    q = np.vstack([points_2d, np.full((1, points_2d.shape[1]), -3.0)])
    return DronePrediction(q=q, err_h=err_h, err_v=0.0, age=age, name="uav_0", yields=yields)


class TestPathClock:
    def test_rate_change_is_limited_each_step(self):
        clock = PathClock(AvoidConfig(), dt=0.1, horizon=20, clearance=2.0)
        track = CircleConfig(radius=5, initial_speed=2, tangential_accel=0).build(np.zeros(3), 0.0)
        blocker = pred(np.tile(track.sample(0.5).position[:2, None], 21))
        rates = []
        for i in range(20):
            others = [blocker] if i < 8 else []
            clock.choose(track, others)
            rates.append(clock.rate)
        drops, rises = -np.diff([1.0] + rates[:8]), np.diff(rates[7:])
        assert rates[7] == 0.0 and rates[-1] == 1.0
        assert drops.max() <= 0.25 + 1e-9 and rises.max() <= 0.1 + 1e-9

    def test_reference_follows_the_path_clock(self):
        clock = PathClock(AvoidConfig(), dt=0.1, horizon=20, clearance=2.0)
        track = CircleConfig(radius=5, initial_speed=2, tangential_accel=0).build(np.zeros(3), 0.0)
        clock.tau, clock.rate = 3.0, 0.5
        blocker = pred(np.tile(track.sample(3.4).position[:2, None], 21))
        reference = clock.choose(track, [blocker])
        assert clock.rate == 0.25
        assert np.allclose(reference.rates[:3], [0.25, 0.0, 0.0])
        assert np.allclose(reference.taus[1:], 3.025)
        point, planned = reference.sample(0.0), track.sample(3.0)
        assert np.allclose(point.position, planned.position)
        assert np.allclose(point.velocity, 0.25 * planned.velocity)
        assert np.allclose(reference.sample(1.0).position, track.sample(3.025).position)

    # Higher GPS uncertainty causes PathClock to slow down earlier so the drone stays on path
    def test_gps_uncertainty_inflates_clearance(self):
        track = CircleConfig(radius=5, initial_speed=2, tangential_accel=0).build(np.zeros(3), 0.0)
        p_ahead = track.sample(1.0).position[:2]
        center = np.array(track.center)
        radial = (p_ahead - center) / np.linalg.norm(p_ahead - center)
        # Place peer 2.3 m radially outside the circle: >= 2.3 m from every point on the path
        # at exact GPS (> 2.0 clearance), but 2.3 - 1.0 = 1.3 < 2.0 when 2 * err_h = 1.0 m.
        peer_pos = p_ahead + 2.3 * radial
        exact = pred(np.tile(peer_pos[:, None], 21), err_h=0.0)
        noisy = pred(np.tile(peer_pos[:, None], 21), err_h=0.5)

        c1 = PathClock(AvoidConfig(), dt=0.1, horizon=20, clearance=2.0, gps_error_scale=2.0)
        c1.choose(track, [exact])
        c2 = PathClock(AvoidConfig(), dt=0.1, horizon=20, clearance=2.0, gps_error_scale=2.0)
        c2.choose(track, [noisy])
        assert c1.rate == 1.0
        assert c2.rate < 1.0

    # AvoidConfig rejects empty or out-of-range rates
    @pytest.mark.parametrize("rates", [(), (-0.1, 1.0), (0.5, 1.2)])
    def test_rejects_invalid_rates(self, rates):
        with pytest.raises(ValidationError):
            AvoidConfig(rates=rates)

    # backup_drones skips clear yielding drones, checks both route and actual position using the
    # rotated CBF radius, and sorts active threats closest first (so max_drones never drops a close
    # malfunctioning yielding peer)
    def test_backup_drones_checks_position_and_sorts_closest_first(self):
        route = np.zeros((3, 21))
        pos = np.array([1.0, 0.0, -3.0])  # drifted 1 m north of route
        far_priority = pred(np.full((2, 21), 10.0), yields=False)
        yielding_clear = pred(np.full((2, 21), 5.0), yields=True)
        # 0.5 m from actual position (1.0, 0.0) even though 1.5 m from route (0.0, 0.0)
        yielding_near_pos = pred(np.tile([[1.5], [0.0]], 21), yields=True)
        chosen = backup_drones(
            route,
            pos,
            [far_priority, yielding_clear, yielding_near_pos],
            d_safe=1.0,
            rotation_angle=0.5,
        )
        assert chosen == [yielding_near_pos, far_priority]

    # default_clearance scales cleanly with d_safe and rotation_angle
    def test_default_clearance_scales_with_d_safe(self):
        assert default_clearance(3.0, 0.5) == pytest.approx(3.0 / np.cos(0.5) + 0.8)


class TestTrajectories:
    def test_circle_reverse_flips_direction(self):
        cw = CircleConfig(radius=5, initial_speed=2, tangential_accel=0).build(np.zeros(3), 0.0)
        ccw = CircleConfig(radius=5, initial_speed=2, tangential_accel=0, reverse=True).build(
            np.zeros(3), 0.0
        )
        p_cw, p_ccw = cw.sample(1.0), ccw.sample(1.0)
        assert p_cw.position[0] == pytest.approx(p_ccw.position[0])
        assert p_cw.position[1] == pytest.approx(-p_ccw.position[1])
        assert p_cw.velocity[1] == pytest.approx(-p_ccw.velocity[1])

    def test_figure_eight_starts_and_ends_at_rest(self):
        fig = FigureEightConfig(length=12, width=6, period=20, laps=1).build(
            np.array([1.0, 2.0, -3.0]), 0.0
        )
        start, end = fig.sample(0.0), fig.sample(fig.total_time)
        np.testing.assert_allclose(start.position, [1.0, 2.0, -3.0], atol=1e-6)
        np.testing.assert_allclose(end.position, [1.0, 2.0, -3.0], atol=1e-6)
        np.testing.assert_allclose(start.velocity, 0.0, atol=1e-6)
        np.testing.assert_allclose(end.velocity, 0.0, atol=1e-6)
        assert fig.done(fig.total_time)


def circle_scenario(avoid: bool) -> list[Drone]:
    base = dict(radius=5, initial_speed=0, tangential_accel=0.5, max_speed=3, laps=1)
    return [
        Drone(0, np.array([0.0, 0.0]), CircleConfig(**base), avoid, AVOID_MPC, AVOID_CFG),
        Drone(
            1,
            np.array([0.0, 5.0]),
            CircleConfig(**base, reverse=True),
            avoid,
            AVOID_MPC,
            AVOID_CFG,
        ),
    ]


def figure_eight_scenario(avoid: bool) -> list[Drone]:
    base = dict(length=12, width=6, period=20, laps=1)
    return [
        Drone(
            i,
            np.array([0.0, 5.0 * i]),
            FigureEightConfig(**base, reverse=bool(i % 2)),
            avoid,
            AVOID_MPC,
            AVOID_CFG,
        )
        for i in range(4)
    ]


class TestClosedLoopAvoidance:
    # Control case: without avoidance, the two crossing circles collide
    def test_circles_collide_without_avoidance(self):
        res = run(circle_scenario(avoid=False), duration=20.0)
        assert res.closest_pair < 0.5

    # With slowdown-first avoidance, uav_0 stays at full speed, uav_1 slows along its path,
    # both stay on route with zero CBF slack, and they keep plenty of clearance
    def test_circles_avoid_by_slowing_down(self):
        res = run(circle_scenario(avoid=True), duration=22.0)
        assert res.closest_pair >= 1.5, f"closest {res.closest_pair:.2f} m"
        assert res.route_error < 0.25, f"off route {res.route_error:.2f} m"
        assert res.slack < 0.01, f"slack {res.slack:.3f} m"
        assert res.fallbacks == 0
        assert res.min_rate[0] == 1.0  # lower ID keeps full speed
        assert res.min_rate[1] < 1.0  # higher ID slows down
        assert all(res.finished.values())

    # Control case: 4 overlapping figure-eights collide without avoidance
    def test_figure_eights_collide_without_avoidance(self):
        res = run(figure_eight_scenario(avoid=False), duration=26.0)
        assert res.closest_pair < 0.5

    # 4 overlapping figure-eights stay clear and on route with slowdown-first avoidance
    def test_figure_eights_avoid_by_slowing_down(self):
        res = run(figure_eight_scenario(avoid=True), duration=30.0)
        assert res.closest_pair >= 1.5, f"closest {res.closest_pair:.2f} m"
        assert res.route_error < 0.30, f"off route {res.route_error:.2f} m"
        assert res.slack < 0.01, f"slack {res.slack:.3f} m"
        assert res.fallbacks == 0
        assert res.min_rate[0] == 1.0
        assert any(res.min_rate[i] < 1.0 for i in (1, 2, 3))

    # Even if a higher-ID drone claims tracking=True yet fails to yield, the lower-ID drone's
    # last-resort backup CBF still prevents a collision
    def test_last_resort_cbf_saves_priority_drone_from_rogue_peer(self):
        drones = circle_scenario(avoid=True)
        drones[1].rogue = True  # uav_1 ignores uav_0 while claiming tracking=True
        res = run(drones, duration=18.0)
        assert res.closest_pair >= 0.95, f"closest {res.closest_pair:.2f} m"

    # With 3 distant lower-ID drones and 1 nearby rogue higher-ID drone (max_drones=3), closest-
    # first sorting in backup_drones keeps the rogue inside the 3 CBF slots instead of colliding
    def test_five_drone_slot_starvation_does_not_drop_close_rogue(self):
        base = dict(radius=5, initial_speed=0, tangential_accel=0.5, max_speed=3, laps=1)
        mpc = MPCConfig(
            max_speed=5.0,
            d_safe=1.0,
            max_drones=3,
            drone_alpha=4.0,
            rotation_angle=0.3,
            accel_weight=0.5,
            jerk_weight=0.0,
        )
        # uav_0, 1, 2 hover far away (lower IDs than victim uav_3); uav_4 is a rogue crossing uav_3
        far_hover = CircleConfig(radius=1, initial_speed=0, tangential_accel=0, max_speed=0.1)
        drones = [
            Drone(0, np.array([30.0, 0.0]), far_hover, True, mpc, AVOID_CFG),
            Drone(1, np.array([30.0, 10.0]), far_hover, True, mpc, AVOID_CFG),
            Drone(2, np.array([30.0, 20.0]), far_hover, True, mpc, AVOID_CFG),
            Drone(3, np.array([0.0, 0.0]), CircleConfig(**base), True, mpc, AVOID_CFG),
            Drone(
                4,
                np.array([0.0, 5.0]),
                CircleConfig(**base, reverse=True),
                True,
                mpc,
                AVOID_CFG,
                rogue=True,
            ),
        ]
        res = run(drones, duration=18.0)
        assert res.closest_pair >= 0.95, f"closest {res.closest_pair:.2f} m"
