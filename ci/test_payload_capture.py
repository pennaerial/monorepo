"""Test a complete exchange and aborts without requiring ROS or Gazebo."""

import json
import math
import sys
import unittest
from collections import Counter
from types import SimpleNamespace

import numpy as np
from test_payload_delivery import image_tags
from test_payload_parking import MOUNT, PKG, ControllerTest, aircraft, coords, survey

# isort: split
from payload.capture import capture_pose
from payload.delivery import Delivery, FrontCamera
from payload.dlz import EDGE_RESERVE, SPAR_OFFSET, airframe_gap, direction, planar_rotation
from payload.pilot import Calibration, Parking
from payload.tag_map import load_tag_map

DOCK = [-0.28, 0.0, 0.0]


def record(pad, xy, heading=0, rover=1):
    lat, lon = coords(xy)
    return dict(
        simulation_only=True,
        payload_id=rover,
        source="aircraft_rtk_and_delivery_tags",
        latitude_deg=lat,
        longitude_deg=lon,
        parked_enu_m=list(xy),
        parked_heading_enu_rad=heading,
        dlz_corners_deg=pad.wgs84.tolist(),
        tag_ids=[20, 21],
    )


def follow(
    test, pilot, pos, yaw, *, loss=(), glitch=None, offset=(0, 0, 0), noise=None, actual_peer=None
):
    """Track the target shafts with an ideal differential drive and limited field of view."""
    xy = pilot.xy + offset[:2]
    angle = pilot.yaw + offset[2]
    ticks = np.zeros(2)
    gyro = 0
    path = []
    radius, track, axle, counts = pilot.calibration.geometry
    gyro_bias, scale = (
        (0.0, np.ones(2))
        if noise is None
        else (noise.uniform(-0.008, 0.008), noise.uniform(0.985, 1.015, 2))
    )
    for i in range(1120):
        now = 1 + i * 0.1
        # Only simulate measurements visible in a forward-facing camera.
        bearing = math.atan2(-xy[1], -xy[0])
        view = math.remainder(bearing - angle, math.tau)
        ids = []
        fin = np.array([-0.048, math.copysign(0.41, xy[1])]) - xy
        fin_view = math.remainder(math.atan2(fin[1], fin[0]) - angle, math.tau)
        if abs(xy[1]) > 0.5 and abs(fin_view) < 0.78 and np.linalg.norm(fin) < 1.9:
            ids = [26] if xy[1] > 0 else [27]
        if abs(view) < 0.78 and math.hypot(*xy) < 2.45:
            if xy[0] > 0.2:
                ids += [23, 24]
            elif xy[0] < -0.36:
                ids += [20, 21]
            elif xy[0] < -0.24:
                ids += [21]
        vision = None
        if i % 2 == 0 and ids and pilot.phase not in loss and (pilot.returning or len(ids) > 1):
            vision = (round(now * 1e9), np.r_[xy - SPAR_OFFSET, -0.0644], angle, ids)
            if noise is not None:
                stamp, base, heading, ids = vision
                base[:2] += noise.uniform(-0.005, 0.005, 2)
                heading = math.remainder(heading + noise.uniform(-0.01, 0.01), math.tau)
                vision = None if noise.random() < 0.03 else (stamp, base, heading, ids)
            if glitch:
                vision = glitch(pilot, vision)
        left, right = pilot.step(
            now, np.rint(ticks), gyro + gyro_bias, aircraft(pos, yaw, now), vision
        )
        path.append((pilot.phase, xy.copy(), angle))
        test.assertTrue(np.isfinite([left, right]).all())
        test.assertLessEqual(max(abs(left), abs(right)), 7)
        test.assertGreater(airframe_gap(xy), 0.0)
        test.assertGreaterEqual(pilot.landing.edge_gap(xy), EDGE_RESERVE)
        if pilot.peer is not None:
            test.assertGreaterEqual(math.dist(xy, pilot.peer), 0.25)
        if actual_peer is not None:
            test.assertGreaterEqual(math.dist(xy, actual_peer), 0.27)
        if pilot.phase in ("hold", "ready"):
            test.assertEqual((left, right), (0, 0))
            return path, now
        ticks += np.array([left, right]) * 0.1 * counts / math.tau
        left, right = np.array([left, right]) * scale
        gyro = (right - left) * radius / track
        next_angle = math.remainder(angle + gyro * 0.1, math.tau)
        xy += (
            direction(angle + gyro * 0.05) * ((left + right) * 0.05 * radius)
            + (direction(angle) - direction(next_angle)) * axle
        )
        angle = next_angle
    test.fail("No terminal state")


class ExchangeTests(ControllerTest):
    def setUp(self):
        self.pad = survey()
        self.wait = record(self.pad, [-0.9144, 0.9144], -math.pi / 4)

    def launch(
        self, yaw=0, pos=(0, 0), *, old=None, peer=None, calibration=Calibration(), rover_id=None
    ):
        if rover_id is None:
            rover_id = 0 if old is None else 1
        return Parking(
            self.lib,
            self.pad,
            Delivery(rover_id, [0, 0, 0], MOUNT),
            aircraft(pos, yaw),
            DOCK,
            parked=old,
            peer=peer,
            simulation=True,
            calibration=calibration,
        )

    def test_delivery_and_return_from_other_side(self):
        for yaw in (0.0, math.pi, -math.pi / 2, math.pi / 2):
            with self.subTest(yaw=yaw):
                outbound = self.launch(yaw, peer=self.wait)
                path, now = follow(self, outbound, (0, 0), yaw, offset=(0, 0.018, 0))
                self.assertTrue(outbound.ready, outbound.reason)
                self.assertLess(outbound.landing.edge_gap(path[-1][1]), 0.25)
                parked = json.loads(outbound.save(now, self.folder.name).read_text())
                inbound = self.launch(yaw, old=self.wait, peer=parked)
                path, now = follow(self, inbound, (0, 0), yaw)
                self.assertTrue(inbound.ready, f"{inbound.reason}, {path[-1]}")
                self.assertEqual(
                    set(i[0] for i in path),
                    {"acquire", "transit", "align", "dock", "verify", "ready"},
                )
                np.testing.assert_allclose(path[-1][1], DOCK[:2], atol=0.02)
                self.assertLess(abs(path[-1][2]), 0.1)
                with self.assertRaises(ValueError):
                    inbound.save(now, self.folder.name)

    def test_missing_alignment_or_failing_vision_stops(self):
        for loss in [("acquire",), ("dock",), ("verify",)]:
            with self.subTest(loss=loss):
                p = self.launch(old=self.wait)
                path, _ = follow(self, p, (0, 0), 0, loss=loss)
                self.assertEqual(p.phase, "hold")
                self.assertEqual(p.step(102, [10, 10], 0, aircraft([0, 0]), None), (0, 0))
                if loss == ("acquire",):
                    axle = p.calibration.geometry[2]
                    pivot = path[0][1] + direction(path[0][2]) * axle
                    for _, xy, yaw in path:
                        np.testing.assert_allclose(xy + direction(yaw) * axle, pivot, atol=1e-5)

    def test_wrong_face_cannot_authorize_handoff(self):
        def wrong_face(p, v):
            return (*v[:3], [23, 24]) if p.phase in ("align", "dock", "verify") else v

        p = self.launch(old=self.wait)
        follow(self, p, (0, 0), 0, glitch=wrong_face)
        self.assertEqual(p.phase, "hold")

    def test_record_is_bound_to_rover_and_site(self):
        for change in [
            dict(payload_id=0),
            dict(tag_ids=[21]),
            dict(parked_heading_enu_rad=math.nan),
            dict(parked_enu_m=[0, 0]),
            dict(simulation_only=False),
            dict(dlz_corners_deg=survey(0.15).wgs84.tolist()),
        ]:
            with self.assertRaises(ValueError):
                self.launch(old=self.wait | change)
        with self.assertRaises(ValueError):
            self.launch(peer=self.wait | dict(payload_id=0))
        with self.assertRaises(ValueError):
            self.launch(old=self.wait, peer=self.wait)
        with self.assertRaises(ValueError):
            self.launch(old=record(self.pad, [0.05, 0.1]))
        with self.assertRaises(ValueError):
            self.launch(peer=record(self.pad, [-0.45, 0]))

    def test_reordered_survey_and_second_landing(self):
        self.pad = survey()
        old = self.wait | dict(dlz_corners_deg=self.pad.wgs84[::-1].tolist())
        p = self.launch(0.4, (0.06, -0.15), old=old)
        np.testing.assert_allclose(p.xy, planar_rotation(-0.4) @ [-0.9744, 1.0644], atol=1e-5)
        self.assertAlmostEqual(p.yaw, -math.pi / 4 - 0.4, places=5)

    def test_repeat_images_cannot_lock(self):
        p = self.launch(old=self.wait)

        def repeat(p, v):
            return (1, *v[1:])

        path, _ = follow(self, p, (0, 0), 0, glitch=repeat)
        self.assertEqual(p.phase, "hold")
        self.assertNotIn("transit", [q[0] for q in path])

    def test_no_center_fallback(self):
        for x in (0.0, 0.2, 0.4, -0.35, 0.8, 1.05):
            try:
                p = self.launch(pos=(x, 0))
            except ValueError:
                continue
            self.assertGreaterEqual(p.landing.edge_gap(p.target), 0.189)
            self.assertLessEqual(p.landing.edge_gap(p.target), 0.216)
            self.assertLessEqual(np.linalg.norm(p.target), 1.42 + 1e-5)
        with self.assertRaises(ValueError):
            self.launch(calibration=Calibration(vision_range_m=math.nan))

    def test_room_to_pivot_and_centered_fallback(self):
        # A centered landing needs the outer corners for parking clearance.
        centered = self.launch()
        self.assertAlmostEqual(centered.landing.edge_gap(centered.target), 0.190, places=4)
        shifted = self.launch(pos=(0.05, -0.04))
        self.assertAlmostEqual(shifted.landing.edge_gap(shifted.target), 0.215, places=4)
        for pilot in (centered, shifted):
            self.assertGreaterEqual(airframe_gap(pilot.target), 0.83)
            self.assertGreater(abs(pilot.landing.enu(pilot.target)).min(), 0.9)

    def test_early_blocked_exchange_and_tight_boundary(self):
        with self.assertRaisesRegex(ValueError, "acquisition range"):
            self.launch(pos=(1.0, -0.9), peer=self.wait)
        with self.assertRaisesRegex(ValueError, "acquisition range"):
            self.launch(pos=(1.0, -0.9), old=self.wait)
        with self.assertRaisesRegex(ValueError, "perimeter"):
            self.launch(pos=(-0.35, -0.35), yaw=math.radians(60), peer=self.wait)
        p = self.launch(pos=(-1.2192, 0.0), yaw=math.pi, peer=self.wait)
        e, n = p.landing.enu(p.target)
        self.assertLess(abs(e), 0.4)
        self.assertGreater(abs(n), 0.9)
        self.assertLess(abs(n), 1.0)

    def test_non_default_dock_configuration(self):
        for x, y, h in [(-0.31, 0.02, 0.03), (-0.29, -0.015, -0.05)]:
            p = Parking(
                self.lib,
                self.pad,
                Delivery(1, [0, 0, 0], MOUNT),
                aircraft([0, 0]),
                [x, y, h],
                parked=self.wait,
                simulation=True,
                calibration=Calibration(dock_tolerance=(0.015, 0.02, 0.08)),
            )
            path, _ = follow(self, p, (0, 0), 0)
            self.assertTrue(p.ready, p.reason)
            np.testing.assert_allclose(path[-1][1], [x, y], atol=0.015)
            self.assertLess(abs(path[-1][2] - h), 0.08)

    def test_after_drop_estimator_recovery(self):
        def intermittent(p, v):
            # Drop one frame from the final approach, within its stop timeout.
            if p.phase == "dock" and not hasattr(p, "missed"):
                p.missed = True
                return None
            return v

        p = self.launch(old=self.wait)
        follow(self, p, (0, 0), 0, glitch=intermittent)
        self.assertTrue(p.missed)
        self.assertTrue(p.ready, p.reason)

    def test_frozen_aircraft_and_wheel_jam(self):
        for frozen in [True, False]:
            p = self.launch()
            for i in range(19):
                now = 1 + i * 0.1
                plane = aircraft((0, 0), now=1 if frozen else now)
                result = p.step(now, [0, 0], 0, plane, None)
            self.assertEqual(p.phase, "hold")
            self.assertEqual(result, (0, 0))


class CaptureCameraTest(unittest.TestCase):
    def setUp(self):
        self.camera = FrontCamera(
            load_tag_map(PKG / "config/aircraft_apriltag_map.yaml"), [0.058, 0, 0.05]
        )
        f = 640 / math.tan(0.87)
        self.k = [f, 0, 640, 0, f, 480, 0, 0, 1]

    def test_front_back_single_close(self):
        for name, x, yaw, ids in [
            ("front", -0.85, 0, [20, 21, 22]),
            ("back", 0.85, math.pi, [23, 24, 25]),
            ("center", -0.32, 0, [21]),
        ]:
            base, h, used = capture_pose(
                self.camera, image_tags(name), self.k, [], [x, 0.005], yaw + 0.02
            )
            np.testing.assert_allclose(base[:2] + SPAR_OFFSET, [x, 0], atol=0.012)
            self.assertLess(abs(math.remainder(h - yaw, math.tau)), 0.04)
            self.assertEqual(ids, used)

    def test_ambiguity_and_range(self):
        for tags, x in [
            (image_tags("front") + image_tags("back"), -0.85),
            (image_tags("front") * 2, -0.85),
            (image_tags("center"), -0.85),
            (image_tags("front"), 0.85),
            ([], 0),
        ]:
            with self.assertRaises(ValueError):
                capture_pose(self.camera, tags, self.k, [], [x, 0], 0)

    def test_partial_tag_and_warp(self):
        front = image_tags("front")
        front[0].corners.pop()
        with self.assertRaises(ValueError):
            capture_pose(self.camera, front, self.k, [], [-0.85, 0.0], 0.0)
        front = image_tags("front")
        bad = next(t for t in front if t.id == 22)
        bad.corners[0].x += 17
        base, _, ids = capture_pose(self.camera, front, self.k, [], [-0.85, 0.0], 0.0)
        self.assertEqual(ids, [20, 21])
        self.assertLess(math.dist(base[:2] + SPAR_OFFSET, [-0.85, 0]), 0.01)

    def test_distant_fin_uses_bearing_and_rejects_small_tags(self):
        for sign, tag in ((1, 26), (-1, 27)):
            heading = -sign * math.pi / 2
            for distance in (2.05, 2.85):
                xy = np.array([-0.048, sign * distance])
                rotation = planar_rotation(heading)
                lens = np.r_[
                    xy - SPAR_OFFSET + rotation @ self.camera.offset[:2],
                    self.camera.expected_z + self.camera.offset[2],
                ]
                delta = self.camera.all_points[tag] - lens
                forward, left = (delta[:, :2] @ rotation).T
                corners = [
                    SimpleNamespace(x=x, y=y)
                    for x, y in zip(
                        640 - left * self.k[0] / forward, 480 - delta[:, 2] * self.k[4] / forward
                    )
                ]
                detection = SimpleNamespace(
                    family=self.camera.family,
                    id=tag,
                    hamming=0,
                    decision_margin=60,
                    corners=corners,
                )
                args = self.camera, [detection], self.k, [], xy + [0.015, 0.01], heading + 0.08
                if distance > 2.5:
                    with self.assertRaises(ValueError):
                        capture_pose(*args)
                else:
                    base, h, ids = capture_pose(*args)
                    self.assertEqual(ids, [tag])
                    self.assertLess(abs(h - heading), 0.025)
                    self.assertLess(math.dist(base[:2] + SPAR_OFFSET, xy), 0.025)


def sweep(count, perturbed, chain=False):
    """Exercise steering across random landings, retaining all holds and their seeds."""
    if count < 1:
        raise ValueError("Expected a positive number of trials")
    case = ExchangeTests()
    case.setUpClass()
    outcomes = Counter()
    examples = {}
    try:
        case.setUp()
        waiting = case.wait
        last_stop = None
        for seed in range(count):
            rng = np.random.default_rng(seed)
            center = rng.uniform(-1.2192, 1.2192, 2)
            yaw = rng.uniform(-math.pi, math.pi)
            if seed % 2:
                yaw = math.atan2(center[1], center[0]) + rng.uniform(-0.25, 0.25)
            noise = np.random.default_rng(seed + 100000) if perturbed else None
            stage = "preflight"
            try:
                waiting_id = waiting["payload_id"]
                outgoing = case.launch(yaw, center, peer=waiting, rover_id=1 - waiting_id)
                stage = "delivery"
                release_error = (0, rng.uniform(-0.02, 0.02), rng.uniform(-0.04, 0.04))
                wait_error = rng.uniform([-0.02, -0.02, -0.1], [0.02, 0.02, 0.1])
                stationary = outgoing.peer + wait_error[:2]
                if last_stop is not None:
                    # Only the plant and scorer get the true prior stop. The
                    # new pilots receive the JSON file and this landing's RTK.
                    stationary = outgoing.landing.local(last_stop[0])
                path, now = follow(
                    case,
                    outgoing,
                    center,
                    yaw,
                    offset=release_error,
                    noise=noise,
                    actual_peer=stationary,
                )
                if not outgoing.ready:
                    raise ValueError(outgoing.reason)
                parked = json.loads(outgoing.save(now, case.folder.name).read_text())
                case.assertGreaterEqual(airframe_gap(path[-1][1]), 0.8, seed)
                case.assertLessEqual(math.dist(path[-1][1], outgoing.target), 0.075, seed)
                parked_xy = path[-1][1]
                parked_heading = math.remainder(yaw + path[-1][2], math.tau)
                stage = "handoff"
                inbound = case.launch(yaw, center, old=waiting, peer=parked, rover_id=waiting_id)
                stage = "capture"
                if last_stop is not None:
                    wait_error[:2] = stationary - inbound.xy
                    wait_error[2] = math.remainder(last_stop[1] - yaw - inbound.yaw, math.tau)
                path, now = follow(
                    case,
                    inbound,
                    center,
                    yaw,
                    offset=wait_error,
                    noise=noise,
                    actual_peer=parked_xy,
                )
                if not inbound.ready:
                    raise ValueError(inbound.reason)
                error = np.r_[path[-1][1] - inbound.dock[:2], path[-1][2] - inbound.dock[2]]
                case.assertTrue(
                    (np.abs(error) <= inbound.calibration.dock_tolerance).all(), (seed, error)
                )
                outcomes["aligned"] += 1
                if chain:
                    waiting = parked
                    last_stop = outgoing.landing.enu(parked_xy), parked_heading
            except ValueError as exc:
                key = f"{stage} / {exc}"
                outcomes[key] += 1
                examples.setdefault(key, []).append(seed)
                if chain and stage != "preflight":
                    # A hold after release requires physical intervention.
                    # Reset the test fixture instead of assuming a recovery.
                    waiting, last_stop = case.wait, None
            except AssertionError as exc:
                raise AssertionError(f"Unsafe result at seed {seed}, {stage}") from exc
    finally:
        case.doClassCleanups()
    print(
        json.dumps(
            dict(
                trials=count,
                perturbed=perturbed,
                chain=chain,
                results=dict(outcomes),
                example_seeds={k: v[:5] for k, v in examples.items()},
            ),
            indent=2,
        )
    )


if __name__ == "__main__":
    if len(sys.argv) > 1 and sys.argv[1] == "--sweep":
        import argparse

        parser = argparse.ArgumentParser()
        parser.add_argument("--sweep", type=int, required=True)
        parser.add_argument("--perturbed", action="store_true")
        parser.add_argument(
            "--chain", action="store_true", help="Swap roles and reuse each verified parking record"
        )
        args = parser.parse_args()
        sweep(args.sweep, args.perturbed, args.chain)
    else:
        unittest.main()
