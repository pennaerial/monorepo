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
    test,
    pilot,
    pos,
    yaw,
    *,
    loss=(),
    glitch=None,
    offset=(0, 0, 0),
    noise=None,
    actual_peer=None,
    tag_range=2.45,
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
        if abs(view) < 0.78 and math.hypot(*xy) < tag_range:
            if xy[0] > 0.2:
                ids += [23, 24]
            elif xy[0] < -0.36:
                ids += [20, 21]
            elif xy[0] < -0.24:
                ids += [21]
        vision = None
        if (
            i % 2 == 0
            and ids
            and pilot.phase not in loss
            and (pilot.returning or pilot.tracker or len(ids) > 1)
        ):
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
        # The standard-lens planner may spend the hatched reserve. The
        # *whole disk* must still fit, including while the rear swings.
        boundary = 0.0 if pilot.calibration.standard_lens else EDGE_RESERVE
        test.assertGreaterEqual(pilot.landing.edge_gap(xy), boundary)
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

    def test_missed_frames_at_rest_restart_verification(self):
        seen = []

        def burst(pilot, frame):
            if pilot.phase == "verify":
                seen.append(frame[0])
                if len(seen) <= 4:
                    return None
            return frame

        p = self.launch(old=self.wait)
        path, _ = follow(self, p, (0, 0), 0, glitch=burst)
        self.assertTrue(p.ready, p.reason)
        self.assertGreaterEqual(len(seen), 8)
        self.assertGreaterEqual(seen[-1] - seen[4], 650_000_000)
        stopped = [xy for phase, xy, _ in path if phase == "verify"]
        for xy in stopped:
            np.testing.assert_allclose(xy, stopped[0], atol=1e-6)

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
                p = self.launch(pos=(x, 0), calibration=Calibration(vision_range_m=1.42))
            except ValueError:
                continue
            self.assertGreaterEqual(p.landing.edge_gap(p.target), 0.189)
            self.assertLessEqual(p.landing.edge_gap(p.target), 0.256)
            self.assertLessEqual(np.linalg.norm(p.target), 1.42 + 1e-5)
        with self.assertRaises(ValueError):
            self.launch(calibration=Calibration(vision_range_m=math.nan))

    def test_room_to_pivot_and_centered_fallback(self):
        # Leave space to pivot after a new landing with an unknown heading.
        default = self.launch()
        self.assertAlmostEqual(default.landing.edge_gap(default.target), 0.255, places=4)
        # A stricter aircraft clearance requires the outer ring at center.
        limits = Calibration(fallback_gap_m=0.80)
        centered = self.launch(calibration=limits)
        self.assertAlmostEqual(centered.landing.edge_gap(centered.target), 0.190, places=4)
        shifted = self.launch(pos=(0.05, -0.04), calibration=limits)
        self.assertAlmostEqual(shifted.landing.edge_gap(shifted.target), 0.215, places=4)
        for pilot in (centered, shifted):
            self.assertGreaterEqual(airframe_gap(pilot.target), 0.83)
            self.assertGreater(abs(pilot.landing.enu(pilot.target)).min(), 0.9)

    def test_early_blocked_exchange_and_tight_boundary(self):
        limits = Calibration(vision_range_m=1.42, capture_range_m=2.35, fallback_gap_m=0.80)
        with self.assertRaisesRegex(ValueError, "acquisition range"):
            self.launch(pos=(1.0, -0.9), peer=self.wait, calibration=limits)
        with self.assertRaisesRegex(ValueError, "acquisition range"):
            self.launch(pos=(1.0, -0.9), old=self.wait, calibration=limits)
        with self.assertRaisesRegex(ValueError, "perimeter"):
            self.launch(
                pos=(-0.35, -0.35), yaw=math.radians(60), peer=self.wait, calibration=limits
            )
        p = self.launch(pos=(-1.2192, 0.0), yaw=math.pi, peer=self.wait, calibration=limits)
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

    def test_long_reverse_reaches_northeast_corner(self):
        # Southeast touchdown with the dock almost north. The old range
        # estimate stopped halfway up the east edge despite a clear route.
        center, yaw = (0.692, -0.965), math.radians(-86.667)
        limited = self.launch(yaw, center, calibration=Calibration(vision_range_m=1.42))
        self.assertLess(limited.landing.enu(limited.target)[1], 0.5)
        for tracked in (False, True):
            pilot = self.launch(yaw, center, calibration=Calibration(standard_lens=tracked))
            # A long reverse magnifies yaw error. Leave another 40 mm
            # for the first pivot when this rover is picked up again.
            np.testing.assert_allclose(pilot.landing.enu(pilot.target), [0.8642, 0.8642], atol=1e-4)
            self.assertGreater(np.linalg.norm(pilot.target), 1.83)
            path, now = follow(self, pilot, center, yaw)
            self.assertTrue(pilot.ready, pilot.reason)
            self.assertLess(math.dist(path[-1][1], pilot.target), 0.075)
            self.assertGreaterEqual(len(pilot.record(now)["tag_ids"]), 2)

    def test_detour_is_driven_and_still_allows_capture(self):
        # The tighter start needs a wing tag during the initial turn. The
        # pair-only mode takes a larger turn with the peer farther away.
        for tracked, center, degrees, obstacle in (
            (True, (-0.125, 0.539), 87.8, [-0.264, -0.219]),
            (False, (0.322, 0.613), 92.8, [0.406, -0.61]),
        ):
            yaw = math.radians(degrees)
            peer = record(self.pad, obstacle, math.radians(90))
            p = self.launch(yaw, center, peer=peer, calibration=Calibration(standard_lens=tracked))
            self.assertGreater(len(p.route), 1)
            direct = np.linspace([-0.395, 0], p.target, 200)
            self.assertLess(np.linalg.norm(direct - p.peer, axis=1).min(), 0.35)
            path, now = follow(self, p, center, yaw, actual_peer=p.peer)
            self.assertTrue(p.ready, p.reason)
            self.assertLess(min(math.dist(p.route[0], xy) for _, xy, _ in path), 0.04)
            actual = path[-1][1]
            back = self.launch(yaw, center, old=peer, peer=p.record(now))
            follow(self, back, center, yaw, actual_peer=actual)
            self.assertTrue(back.ready, back.reason)

    def test_reverse_leaves_room_for_error_in_the_previous_landing(self):
        # Two independently biased landings put the waiting rover 89 mm
        # closer to the reverse lane than its saved position (seed 146966).
        center, yaw = (-0.255099, 0.418231), math.radians(128.352871)
        peer = record(self.pad, [0.896673, -0.441694])
        actual = np.array([-1.398043, -0.281511])
        pilot = self.launch(yaw, center, peer=peer, calibration=Calibration(standard_lens=True))
        # A usable print on the opposite wing opens the southwest
        # corner. The route no longer has to pass this rover at all.
        np.testing.assert_allclose(pilot.landing.enu(pilot.target), [-0.8642, -0.8642], atol=1e-4)
        path, _ = follow(self, pilot, center, yaw, actual_peer=actual)
        self.assertTrue(pilot.ready, pilot.reason)
        self.assertGreater(min(math.dist(xy, actual) for _, xy, _ in path), 1.0)

    def test_detour_leaves_room_for_an_85_mm_error_in_the_waiting_pose(self):
        center, yaw = (0.02608, 0.58924), math.radians(116.053)
        peer = record(self.pad, [0.92949, -0.41619], math.atan2(0.41619, -0.92949))
        pilot = self.launch(yaw, center, peer=peer, calibration=Calibration(standard_lens=True))
        actual = pilot.peer + planar_rotation(-yaw) @ [-0.046952, -0.070856]
        self.assertGreater(len(pilot.route), 1)
        np.testing.assert_allclose(pilot.landing.enu(pilot.target), [0.9042, -0.9042], atol=1e-4)
        path, _ = follow(self, pilot, center, yaw, actual_peer=actual)
        self.assertTrue(pilot.ready, pilot.reason)
        self.assertGreater(min(math.dist(xy, actual) for _, xy, _ in path), 0.31)

    def test_creep_when_there_is_only_room_for_a_short_reverse(self):
        # The usual initial straight, including the 45 mm alternative,
        # crosses the planning margin in these opposite corners.
        for center, yaw in (
            ((0.5463212, -0.7438805), 2.3695128),
            ((0.2200957, 0.6862133), -1.086009),
        ):
            with self.subTest(center=center):
                p = self.launch(yaw, center, calibration=Calibration(standard_lens=True))
                # Start braking 20 mm before the 31 mm turn point.
                self.assertAlmostEqual(p.reverse_switch, -0.291, places=5)
                self.assertAlmostEqual(p.reverse_speed, 0.030, places=5)
                path, _ = follow(self, p, center, yaw)
                self.assertTrue(p.ready, p.reason)
                turning = [airframe_gap(xy) for phase, xy, _ in path if phase == "drive"]
                self.assertGreater(min(turning), 0.040)

    def test_staging_on_a_diagonal_boundary(self):
        center, yaw = (-0.0325022, 0.7140133), -2.354502
        waiting = record(self.pad, [0.9144, 0.9144], -3 * math.pi / 4)
        p = self.launch(yaw, center, old=waiting)
        self.assertAlmostEqual(math.dist(p.dock[:2], p.route[-1]), 0.0855, places=5)
        path, _ = follow(self, p, center, yaw)
        self.assertTrue(p.ready, p.reason)
        np.testing.assert_allclose(path[-1][1], DOCK[:2], atol=0.02)

    def test_diagonal_docking_pivot_keeps_the_spar_in_view(self):
        center, yaw = (0.7322098, -0.2535799), 1.9320363
        peer = record(self.pad, [0.9382, -0.9382], 0, 0)
        p = self.launch(yaw, center, old=self.wait, peer=peer)
        _, elapsed = follow(self, p, center, yaw, actual_peer=p.peer)
        self.assertTrue(p.ready, p.reason)
        self.assertLess(elapsed, 80)

    def test_single_spar_must_agree_at_intermediate_range(self):
        # All three cases see tag 21 from 60 cm away. A persistent
        # position or heading discrepancy still prevents departure.
        yaw = -math.pi / 2
        center = (0, 0.3144)
        waiting = record(self.pad, [0, 0.9144], yaw)
        for lateral, heading in ((0, 0), (0.05, 0), (0, 0.11)):
            with self.subTest(lateral=lateral, heading=heading):
                p = self.launch(yaw, center, old=waiting)

                def spar_only(_pilot, frame):
                    stamp, base, angle, _ = frame
                    return stamp, base + [0, lateral, 0], angle + heading, [21]

                path, _ = follow(self, p, center, yaw, glitch=spar_only)
                if lateral or heading:
                    self.assertEqual(p.phase, "hold")
                    self.assertNotIn("transit", [phase for phase, _, _ in path])
                else:
                    self.assertTrue(p.ready, p.reason)

    def test_short_final_when_edge_blocks_normal_staging(self):
        for center in ((0, 0.42), (0, 0.52)):
            yaw = -math.pi / 2
            p = self.launch(yaw, center, old=self.wait)
            self.assertLess(p.landing.edge_gap([-0.60, 0]), EDGE_RESERVE)
            self.assertLess(math.dist(p.dock[:2], p.route[-1]), 0.32)
            self.assertAlmostEqual(p.route[-1, 1], 0)
            if center[1] == 0.52:
                self.assertAlmostEqual(math.dist(p.dock[:2], p.route[-1]), 0.12, places=5)
            follow(self, p, center, yaw)
            self.assertTrue(p.ready, p.reason)

    def test_early_steering_still_reaches_a_corner(self):
        center, yaw = (0.682, 0.6165), math.radians(136.1)
        for tracked in (False, True):
            p = self.launch(yaw, center, calibration=Calibration(standard_lens=tracked))
            # Both reach the same corner. The wing tracker can turn even
            # earlier to reserve room for a look back during the curve.
            self.assertAlmostEqual(p.reverse_switch, -0.315 if tracked else -0.365)
            np.testing.assert_allclose(p.landing.enu(p.target), [0.8642, -0.8642], atol=1e-4)
            follow(self, p, center, yaw)
            self.assertTrue(p.ready, p.reason)

    def test_offset_landings_leave_room_for_both_rovers_to_turn(self):
        # Reproduce two independent landings with a measured wait position.
        # The closest stop crowds either the waiting rover or the pad edge.
        for pos, yaw, waiting in (
            ((-0.321877, -0.319876), -1.059679, (-0.867744, 0.846980)),
            ((-0.283092, 0.578156), -0.134465, (-0.890822, 0.894037)),
        ):
            with self.subTest(pos=pos):
                p = self.launch(
                    yaw,
                    pos,
                    peer=record(self.pad, waiting),
                    calibration=Calibration(standard_lens=True),
                )
                self.assertGreater(math.dist(p.target, p.peer), 0.5)
                # The stop can trade a little inset for an unobstructed view.
                # It must still clear the reserve and permit a measured return.
                self.assertGreater(p.landing.edge_gap(p.target), EDGE_RESERVE)
                path, now = follow(self, p, pos, yaw, actual_peer=p.peer)
                self.assertTrue(p.ready, p.reason)
                back = self.launch(
                    yaw,
                    pos,
                    old=record(self.pad, waiting),
                    peer=p.record(now),
                    calibration=Calibration(standard_lens=True),
                )
                follow(self, back, pos, yaw, actual_peer=path[-1][1])
                self.assertTrue(back.ready, back.reason)

    def test_side_on_curve_reserves_a_pivot_after_losing_the_wing(self):
        center, yaw = (-0.3929, -0.5673), math.radians(107.831)
        peer = record(self.pad, [0.9144, -0.9144], 3 * math.pi / 4)
        p = self.launch(yaw, center, peer=peer, calibration=Calibration(standard_lens=True))
        self.assertLess(p.reverse_switch, p.dock[0])

        def drop(_pilot, frame):
            return None if 7_000_000_000 <= frame[0] < 7_600_000_000 else frame

        path, _ = follow(self, p, center, yaw, glitch=drop)
        self.assertTrue(p.ready, p.reason)
        # The corner uses the hatched reserve but leaves the whole disk inside.
        margin = min(p.landing.edge_gap(xy) for _, xy, _ in path)
        self.assertGreater(margin, 0.045)
        self.assertLess(margin, EDGE_RESERVE)

    def test_rear_corner_exchange_rechecks_measured_park(self):
        center, yaw = (-0.280723, 0.380442), math.radians(-66.76182)
        peer = record(self.pad, [-0.9144, 0.9144], -math.pi / 4)
        config = Calibration(standard_lens=True)
        p = self.launch(yaw, center, peer=peer, calibration=config)
        self.assertTrue(p.transit_delivery)
        np.testing.assert_allclose(p.landing.enu(p.target), [-0.9144, -0.9144], atol=1e-4)
        path, now = follow(self, p, center, yaw, actual_peer=p.peer)
        self.assertTrue(p.ready, p.reason)
        saved = p.record(now)
        self.assertEqual(saved["parking_face"], "rear")
        back = self.launch(yaw, center, old=peer, peer=saved, calibration=config)
        np.testing.assert_allclose(back.peer, path[-1][1], atol=0.01)
        for changes in (
            {"parking_face": "front"},
            {"parking_face": "other"},
            {"tag_ids": [21, 25]},
            {"tag_ids": [26, 27]},
            {"tag21_to_base_map_m": [-1.0, 0.0, 0.0]},
        ):
            with self.assertRaises(ValueError):
                self.launch(yaw, center, old=peer, peer={**saved, **changes}, calibration=config)
        follow(self, back, center, yaw, actual_peer=path[-1][1])
        self.assertTrue(back.ready, back.reason)

    def test_early_reverse_turns_away_from_the_wing(self):
        # The usual turn points would put the rover too close to the edge.
        # Only the wing tracker is allowed to turn this early.
        center, yaw = (0.105308, -0.663105), math.radians(117.77704)
        with self.assertRaises(ValueError):
            self.launch(yaw, center)
        p = self.launch(yaw, center, calibration=Calibration(standard_lens=True))
        self.assertAlmostEqual(p.reverse_switch, -0.315, places=5)
        np.testing.assert_allclose(p.landing.enu(p.target), [0.8642, -0.8642], atol=1e-4)
        path, _ = follow(self, p, center, yaw)
        self.assertTrue(p.ready, p.reason)
        first = next(xy for phase, xy, _ in path if phase == "drive")
        self.assertGreater(airframe_gap(first), 0.065)

    def test_edge_correction_does_not_flip_at_fifteen_centimetres(self):
        # Regression from a Gazebo detour. The base can swing across this
        # radius just by pivoting around the drive axle.
        p = self.launch(
            math.radians(163.0219),
            (0.12298, -0.71277),
            peer=record(self.pad, [0.9144, -0.9144]),
            calibration=Calibration(standard_lens=True),
        )
        # Exercise the recorded turn, even when a new landing plan
        # would go straight to a corner instead of this edge stop.
        edge_target = (-0.57864, -0.78011)
        for y in (-0.715, -0.709):
            self.assertFalse(
                p.guidance(p.storage, -0.64, y, 0.34, *edge_target, True, False, p.command)
            )
            self.assertGreater(p.command[0], 0.0)
            p.guidance(p.storage, -0.64, y, 0.34, *edge_target, True, True, p.command)
            self.assertEqual(p.command[0], 0.0)

    def test_nearer_corner_beats_a_long_oblique_edge_route(self):
        center, yaw = (0.455182, 0.380986), math.radians(-98.982145)
        p = self.launch(yaw, center, calibration=Calibration(standard_lens=True))
        np.testing.assert_allclose(p.landing.enu(p.target), [0.9042, 0.9042], atol=1e-4)
        self.assertGreaterEqual(airframe_gap(p.target), 0.33)
        path, now = follow(self, p, center, yaw)
        self.assertTrue(p.ready, p.reason)
        self.assertGreaterEqual(len(p.record(now)["tag_ids"]), 2)
        self.assertLess(math.dist(path[-1][1], p.target), 0.035)

    def test_pivot_near_a_wing_makes_room_before_turning(self):
        center, yaw = (0.521414, -0.534686), math.radians(83.177488)
        waiting = record(self.pad, [0.9144, -0.9144], 3 * math.pi / 4)
        p = self.launch(yaw, center, old=waiting)
        path, _ = follow(self, p, center, yaw)
        self.assertTrue(p.ready, p.reason)
        transit = [airframe_gap(xy) for phase, xy, _ in path if phase == "transit"]
        self.assertGreaterEqual(min(transit), 0.065)
        self.assertGreater(max(transit), transit[0])

    def test_static_corner_lock_with_heading_error(self):
        center, yaw = (0, -0.48), -math.pi / 2
        waiting = record(self.pad, [0.9144, 0.9144], -3 * math.pi / 4)
        p = self.launch(yaw, center, old=waiting)
        # A 2 degree aircraft heading error plus a small saved position
        # error moves the far corner by more than the extra transit margin.
        turn = math.radians(-2)
        xy = planar_rotation(turn) @ p.xy + [0, 0.019]
        self.assertLess(p.landing.edge_gap(xy), EDGE_RESERVE + 0.025)
        path, _ = follow(self, p, center, yaw, offset=(*(xy - p.xy), turn))
        self.assertTrue(p.ready, p.reason)
        self.assertGreaterEqual(sum(phase == "acquire" for phase, _, _ in path), 3)

    def test_first_pair_in_edge_cushion_can_only_wait(self):
        center, yaw = (0, -0.48), -math.pi / 2
        waiting = record(self.pad, [0.9144, 0.9144], -3 * math.pi / 4)
        for offset, expected in [(0.030, "acquire"), (0.045, "hold")]:
            p = self.launch(yaw, center, old=waiting)
            turn = math.radians(-2)
            xy = planar_rotation(turn) @ p.xy + [0, offset]
            self.assertLess(p.landing.edge_gap(xy), EDGE_RESERVE + 0.010)
            fix = (10**9, np.r_[xy - SPAR_OFFSET, -0.0644], p.yaw + turn, [20, 21])
            self.assertEqual(p.step(1.0, [0, 0], 0, aircraft(center, yaw), fix), (0, 0))
            self.assertEqual(p.phase, expected)
            if expected == "acquire":
                for tick in range(1, 17):
                    now = 1 + tick / 10
                    command = p.step(now, [0, 0], 0, aircraft(center, yaw, now), None)
                    self.assertEqual(command, (0, 0))
                self.assertEqual(p.phase, "hold")
        # With fresh pairs the controller can check the corrected bearing
        # and the complete route before giving either wheel a target.
        p = self.launch(yaw, center, old=waiting)
        xy = planar_rotation(turn) @ p.xy + [0, 0.030]
        path, _ = follow(self, p, center, yaw, offset=(*(xy - p.xy), turn))
        self.assertTrue(p.ready, p.reason)
        for phase, location, _ in path[:4]:
            self.assertEqual(phase, "acquire")
            np.testing.assert_allclose(location, xy, atol=1e-6)

    def test_first_pivot_brakes_on_uncertain_survey_edge(self):
        # An observation inside the extra edge buffer during the first
        # pivot may only brake and wait. Without a second pair, stay put.
        center, yaw = (0, -0.48), -math.pi / 2
        waiting = record(self.pad, [0.9144, 0.9144], -3 * math.pi / 4)
        p = self.launch(yaw, center, old=waiting)
        turn = math.radians(-2)
        xy = planar_rotation(turn) @ p.xy + [0, 0.045]
        self.assertLess(p.landing.edge_gap(xy), EDGE_RESERVE)
        self.assertGreaterEqual(p.landing.edge_gap(xy), EDGE_RESERVE - 0.010)
        p.step(1, [0, 0], 0, aircraft(center, yaw), None)
        fix = (1100000000, np.r_[xy - SPAR_OFFSET, -0.0644], p.yaw + turn, [20, 21])
        for i in range(1, 17):
            now = 1 + i * 0.1
            command = p.step(now, [0, 0], 0, aircraft(center, yaw, now), fix if i == 1 else None)
            self.assertEqual(command, (0, 0))
            if i == 1:
                self.assertEqual(p.phase, "acquire")
        self.assertEqual(p.phase, "hold")

    def test_finish_a_late_lock_without_extending_a_blind_scan(self):
        # A pair first appears 100 ms before the scan deadline. Three
        # stationary frames can finish the lock. One cannot restart a scan.
        for frames in (0, 1, 3):
            with self.subTest(frames=frames):
                p = self.launch(old=self.wait)

                def late_lock(pilot, fix):
                    if pilot.phase == "acquire" and fix[0] < 11_000_000_000:
                        if not 10_400_000_000 <= fix[0] < 10_400_000_000 + frames * 200_000_000:
                            return None
                    return fix

                path, now = follow(self, p, (0, 0), 0, glitch=late_lock)
                self.assertEqual(path[95][0], "acquire")
                if frames == 3:
                    self.assertTrue(p.ready, p.reason)
                    self.assertEqual(path[98][0], "transit")
                else:
                    self.assertEqual(p.phase, "hold")
                    self.assertIn("reacquire", p.reason)
                    self.assertAlmostEqual(now, 10.8 if frames else 10.6)

    def test_stationary_axle_localizes_the_edge_before_return(self):
        # Two landings disagree by a few centimetres. The first visual
        # lock is valid, but a rotation alone puts the path too far east.
        center, yaw = (-0.4614, -0.4032), -0.0857
        waiting = record(self.pad, [0.9266, -0.9128], 1.8592)
        peer = record(self.pad, [-0.88, 0.7864], 0, 0)
        p = self.launch(yaw, center, old=waiting, peer=peer)
        path, _ = follow(self, p, center, yaw, offset=(0.043, -0.0284, 0.0218))
        self.assertTrue(p.ready, p.reason)
        self.assertGreaterEqual(sum(phase == "acquire" for phase, _, _ in path), 3)
        self.assertEqual(waiting["parked_enu_m"], [0.9266, -0.9128])

    def test_pivot_away_from_the_fin(self):
        # The short arc would swing the back of the rover into the fin.
        # The endpoints fit. The longer rotation keeps the entire turn clear.
        center, yaw = (-0.4660398, -0.4881482), 1.8169013
        here = center + planar_rotation(yaw) @ [-0.3483554, 0.5046296]
        waiting = record(self.pad, here, yaw - 1.4377673)
        p = self.launch(yaw, center, old=waiting, calibration=Calibration(standard_lens=True))
        path, _ = follow(self, p, center, yaw, offset=(0.0026634, 0.0019803, 0.019357))
        self.assertTrue(p.ready, p.reason)
        self.assertGreaterEqual(
            min(airframe_gap(xy) for phase, xy, _ in path if phase == "transit"), 0.065
        )

    def test_reverse_to_first_waypoint_near_a_fin(self):
        # A front axle turn toward the waypoint swings the base into
        # the wing. A short reverse can reach it while facing the plane.
        center, yaw = (0.6894, -0.2553), 0.0436
        waiting = record(self.pad, [0.843, -0.8591], 2.7624)
        peer = record(self.pad, [-0.8511, -0.8614], 0, 0)
        p = self.launch(yaw, center, old=waiting, peer=peer)
        path, _ = follow(self, p, center, yaw, offset=(0.0728, 0.0273, 0.0519))
        self.assertTrue(p.ready, p.reason)
        steps = [
            (end - start) @ direction(angle)
            for (phase, start, angle), (_, end, _) in zip(path, path[1:])
            if phase == "transit"
        ]
        self.assertLess(min(steps), -0.003)

    def test_make_room_for_a_pivot_next_to_the_delivered_rover(self):
        # Two parked positions from noisy simulated exchanges. Turning
        # on the spot would carry the base inside the peer margin.
        for start, heading, offset, peer in (
            ((-0.795, 0.361), 0.598, (0.008, 0.053, -0.026), [-0.590, 0.645]),
            ((-0.802, -0.416), 0.208, (0.014, -0.029, -0.036), [-0.496, -0.566]),
        ):
            with self.subTest(start=start):
                p = self.launch(
                    old=record(self.pad, start, heading), peer=record(self.pad, peer, 0, 0)
                )
                path, _ = follow(self, p, (0, 0), 0, offset=offset, actual_peer=peer)
                self.assertTrue(p.ready, p.reason)
                self.assertGreater(min(math.dist(pos, peer) for _, pos, _ in path), 0.29)

    def test_already_on_final_uses_repeated_close_spar_only(self):
        def spar_only(_pilot, vision):
            return (*vision[:3], [21])

        yaw = -math.pi / 2
        waiting = record(self.pad, [0, 0.9144], yaw)
        near = self.launch(yaw, (0, 0.52), old=waiting)
        np.testing.assert_allclose(near.route, [near.xy], atol=1e-5)
        path, _ = follow(self, near, (0, 0.52), yaw, glitch=spar_only)
        self.assertTrue(near.ready, near.reason)
        self.assertGreaterEqual(sum(phase == "acquire" for phase, _, _ in path), 3)
        self.assertLess(max(abs(angle) for _, _, angle in path), 0.1)

        far = self.launch(yaw, (0, 0), old=waiting)
        path, _ = follow(self, far, (0, 0), yaw, glitch=spar_only)
        self.assertEqual(far.phase, "hold")
        self.assertNotIn("transit", [phase for phase, _, _ in path])

    def test_tight_exchange_drives_both_legs(self):
        center, yaw = (-0.35, -0.35), math.radians(60)
        p = self.launch(yaw, center, peer=self.wait, calibration=Calibration(standard_lens=True))
        path, now = follow(self, p, center, yaw)
        self.assertTrue(p.ready, p.reason)
        back = self.launch(yaw, center, old=self.wait, peer=p.record(now))
        follow(self, back, center, yaw, actual_peer=path[-1][1])
        self.assertTrue(back.ready, back.reason)

    def test_first_pivot_can_reject_one_path_without_rejecting_the_goal(self):
        # A new stationary fix leaves the base in the edge strip. The
        # shortest path starts with a turn that swings it too far out.
        # Another turn around the fin is still reachable from this heading.
        center, yaw = (-0.33, 0.54), -3.05
        initial = center + planar_rotation(yaw) @ [0.457, -0.359]
        p = self.launch(yaw, center, old=record(self.pad, initial, yaw + 2.54))
        path, _ = follow(self, p, center, yaw, offset=(-0.013, -0.115, -0.066))
        self.assertTrue(p.ready, p.reason)
        self.assertGreater(min(p.landing.edge_gap(xy) for _, xy, _ in path), EDGE_RESERVE + 0.020)

    def test_side_lane_leaves_space_to_face_the_spar(self):
        # When an edge limits the initial reverse, the rover can keep its
        # camera on a wing print while backing along the front of the wing.
        center, yaw = (0.01886024, -0.55146938), 2.06058761
        waiting = record(self.pad, [0.9144, -0.9144], 3 * math.pi / 4)
        config = Calibration(standard_lens=True)
        p = self.launch(yaw, center, peer=waiting, calibration=config)
        self.assertGreater(len(p.route), 1)
        # The base is close to its stop, but a pivot now would crowd the
        # waiting rover. Reacquire the tags instead of accepting the stop.
        self.assertFalse(
            p.guidance(p.storage, -0.425, -0.718, 1.616, *p.target, True, True, p.command)
        )
        self.assertEqual(p.command[0], 0.0)
        path, now = follow(self, p, center, yaw, actual_peer=p.peer)
        self.assertTrue(p.ready, p.reason)
        back = self.launch(yaw, center, old=waiting, peer=p.record(now), calibration=config)
        follow(self, back, center, yaw, actual_peer=path[-1][1])
        self.assertTrue(back.ready, back.reason)

    def test_steering_correction_rolls_away_from_the_peer(self):
        center, yaw = (0.13621093, 0.66565228), -2.29858305
        waiting = record(self.pad, [0.9144, 0.9144], -3 * math.pi / 4)
        p = self.launch(yaw, center, peer=waiting, calibration=Calibration(standard_lens=True))
        # Turning on the spot swings the rear toward the parked rover.
        self.assertFalse(
            p.guidance(p.storage, -0.397, 0.346, -1.28, -0.37, 0.373, False, False, p.command)
        )
        self.assertGreater(p.command[0], 0.0)

    def test_reverse_steers_inside_the_gap_between_a_fin_and_a_parked_rover(self):
        p = self.launch(calibration=Calibration(standard_lens=True))
        p.phase = "drive"
        p.xy = np.array([-0.330, -0.400])
        p.yaw = 1.20
        p.peer = np.array([-0.650, -0.423])
        p.tracker.dt = 0.1
        p.tracker.command = (-3.0, -3.0)
        radius, track, axle, _ = p.calibration.geometry

        def predict(rates):
            left, right = rates
            turn = (right - left) * radius * 0.3 / track
            run = (right + left) * radius * 0.15
            return (
                p.xy
                + direction(p.yaw + turn / 2) * run
                + (direction(p.yaw) - direction(p.yaw + turn)) * axle
            )

        # A straight reverse spends the buffer for error between landings.
        # Keep moving away from the spar and leave more room at the peer.
        target = -3.0 * radius
        before = predict(p.tracker.command)
        result = p.tracker.drive(p, target, 0)
        after = predict(result)
        self.assertGreater(math.dist(after, p.peer), math.dist(before, p.peer) + 0.002)
        self.assertGreater(airframe_gap(after), 0.065)
        self.assertLess(sum(result), 0)
        for value in result:
            self.assertLessEqual(abs(value + 3), 1.201)

        # A lost tag asks for a stationary scan. The passing correction
        # cannot turn a pivot request into a translation.
        p.tracker.command = (0.0, 0.0)
        left, right = p.tracker.drive(p, 0.0, -0.6)
        self.assertGreater(left, 0)
        self.assertAlmostEqual(left + right, 0.0)

    def test_corner_stop_preserves_a_wide_exchange_lane(self):
        center, yaw = (0.584614, -0.4973055), math.radians(88.8705642)
        waiting = record(self.pad, [0.9144, 0.9144], -3 * math.pi / 4)
        config = Calibration(standard_lens=True, fallback_gap_m=0.35)
        p = self.launch(yaw, center, peer=waiting, calibration=config)
        np.testing.assert_allclose(p.landing.enu(p.target), [-0.6792, 0.6792], atol=1e-4)
        path, now = follow(self, p, center, yaw)
        self.assertTrue(p.ready, p.reason)
        self.assertGreaterEqual(airframe_gap(path[-1][1]), config.fallback_gap_m)
        back = self.launch(yaw, center, old=waiting, peer=p.record(now), calibration=config)
        follow(self, back, center, yaw, actual_peer=path[-1][1])
        self.assertTrue(back.ready, back.reason)

    def test_close_exchange_saves_room_for_a_view_change(self):
        center = (-0.5592431, 0.5285514)
        yaw = math.radians(-86.0366836)
        waiting = record(self.pad, [0.9144, 0.9144], -3 * math.pi / 4)
        p = self.launch(yaw, center, peer=waiting, calibration=Calibration(standard_lens=True))
        self.assertEqual(p.park_gap_m, EDGE_RESERVE)
        bearing = math.atan2(-p.target[1], -p.target[0])
        for remaining, settle in [(0.014, False), (0.007, True)]:
            point = p.target + direction(bearing) * remaining
            self.assertEqual(
                p.guidance(p.storage, *point, bearing, *p.target, True, False, p.command), settle
            )

    def test_tight_boundary_landings_keep_a_return_route(self):
        # A wider wing-tracked turn or the outermost parking position
        # can open a route even when the larger airframe gap is required.
        waiting = record(self.pad, [0.9144, 0.9144], -3 * math.pi / 4)
        for center, degrees, exchange in (
            ((-0.5592431, 0.5285514), -86.0366836, True),
            ((-0.1511732, 0.4926457), -91.0978622, True),
            ((0.1582517, 0.5813845), -99.4644018, False),
            ((0.5557312, -0.5613936), 84.9661022, False),
            ((-0.5213122, 0.4160633), -3.5091647, True),
        ):
            yaw = math.radians(degrees)
            peer = waiting if exchange else None
            for requested in (0.12, 0.35):
                with self.subTest(center=center, gap=requested):
                    config = Calibration(standard_lens=True, fallback_gap_m=requested)
                    p = self.launch(yaw, center, peer=peer, calibration=config)
                    path, now = follow(self, p, center, yaw)
                    self.assertTrue(p.ready, p.reason)
                    self.assertGreaterEqual(p.park_gap_m, requested)
                    self.assertGreaterEqual(airframe_gap(path[-1][1]), p.park_gap_m)
                    if exchange:
                        back = self.launch(
                            yaw, center, old=peer, peer=p.record(now), calibration=config
                        )
                        follow(self, back, center, yaw, actual_peer=path[-1][1])
                        self.assertTrue(back.ready, back.reason)

    def test_approach_through_a_narrow_fin_passage(self):
        # The 120 mm planning buffer closes these routes. Retain the
        # 65 mm live limit and check the actual base through every turn.
        waiting = record(self.pad, [0.9144, 0.9144], -3 * math.pi / 4)
        for center, yaw in (
            ((-0.3616053, -0.7237699), 0.7259913),
            ((-0.4030447, -0.3161017), 0.5507480),
            ((-0.3275211, -0.4413631), 0.8815265),
        ):
            with self.subTest(center=center):
                p = self.launch(
                    yaw, center, old=waiting, calibration=Calibration(standard_lens=True)
                )
                path, _ = follow(self, p, center, yaw)
                self.assertTrue(p.ready, p.reason)
                gap = min(
                    airframe_gap(xy) for phase, xy, _ in path if phase in ("acquire", "transit")
                )
                self.assertGreaterEqual(gap, 0.065)

    def test_reverse_past_a_waiting_rover_between_sampled_angles(self):
        center, yaw = (0.4699147, 0.0356803), -2.7069714
        waiting = record(self.pad, [0.9144, 0.9144], -3 * math.pi / 4)
        config = Calibration(standard_lens=True)
        p = self.launch(yaw, center, peer=waiting, calibration=config)
        # Recheck the measured separation along the entire reverse. A
        # shorter exit can reach this stop without an intermediate turn.
        path, now = follow(self, p, center, yaw, actual_peer=p.peer)
        self.assertTrue(p.ready, p.reason)
        self.assertGreater(min(math.dist(xy, p.peer) for _, xy, _ in path), 0.30)
        back = self.launch(yaw, center, old=waiting, peer=p.record(now), calibration=config)
        follow(self, back, center, yaw, actual_peer=path[-1][1])
        self.assertTrue(back.ready, back.reason)

    def test_reacquiring_in_fin_passage_does_not_repeat_the_turn(self):
        # Two landings can leave a narrow gap between a fin and the
        # delivered rover. A corrected pose in that gap used to send
        # capture back to the same turn after every map reacquisition.
        center, yaw = (-0.40809916, 0.17692473), -0.35553092
        waiting = record(self.pad, [-0.88682104, -0.90430233], 0.6525603)
        delivered = record(self.pad, [-0.90947111, 0.88433736], rover=0)
        p = self.launch(
            yaw, center, old=waiting, peer=delivered, calibration=Calibration(standard_lens=True)
        )
        path, _ = follow(
            self,
            p,
            center,
            yaw,
            offset=(-0.0048, -0.0123, 0.0116),
            actual_peer=[-0.71900837, 0.48903680],
        )
        self.assertTrue(p.ready, p.reason)
        # Either fin can be shorter. Check progress on the chosen side,
        # allowing for the rear swinging on each visual reacquisition.
        lateral = np.array([abs(y) for _, (x, y), _ in path if x < -0.30])
        # The turn onto the front face can start inside the end of a fin.
        self.assertGreater(np.max(lateral), 0.425)
        self.assertLess(np.max(lateral - np.minimum.accumulate(lateral)), 0.09)

    def test_stopped_fix_recovers_a_tight_passage_at_the_fin(self):
        # Rendered landing pair 20107. The first stationary lock rotates
        # the pad estimate. The extra 45 mm at a turn no longer fits,
        # but there is still a path with 30 mm beyond the edge reserve.
        center, yaw = (-0.50380122, 0.49770791), -0.18314448
        waiting = record(self.pad, [0.85321507, -0.84934378], 2.64969)
        delivered = record(self.pad, [-0.93905389, 0.89868311], rover=0)
        p = self.launch(
            yaw, center, old=waiting, peer=delivered, calibration=Calibration(standard_lens=True)
        )
        path, _ = follow(
            self,
            p,
            center,
            yaw,
            offset=(0.04025, 0.07015, 0.0337),
            actual_peer=[-0.493, 0.316],
        )
        self.assertTrue(p.ready, p.reason)
        self.assertIn("transit", {phase for phase, _, _ in path})
        self.assertLess(math.dist(path[-1][1], DOCK[:2]), 0.02)

    def test_capture_prefers_room_to_pivot_at_the_fin(self):
        # Projected exchange seed 39. The shorter side leaves too little
        # room to turn back toward the fin under the measured pose error.
        center, yaw = (-0.06504565, -0.25705594), 2.80461749
        waiting = record(self.pad, [-0.9144, -0.9144], math.pi / 4)
        delivery = self.launch(
            yaw, center, peer=waiting, calibration=Calibration(standard_lens=True)
        )
        parked = record(self.pad, delivery.landing.enu(delivery.target), rover=0)
        capture = self.launch(yaw, center, old=waiting, peer=parked)
        self.assertTrue(any(y < -0.60 for _, y in capture.route))
        self.assertGreater(min(capture.landing.edge_gap(p) for p in capture.route), 0.20)

    def test_corner_before_a_shorter_edge_route(self):
        # An early turn and two bends get past the rover at the opposite
        # corner. A straight line would have put us partway along an edge.
        center, yaw = (0.03425034, 0.50097551), math.radians(47.57994443)
        waiting = record(self.pad, [-0.9144, -0.9144], math.pi / 4)
        config = Calibration(standard_lens=True)
        out = self.launch(yaw, center, peer=waiting, calibration=config)
        self.assertGreater(len(out.route), 1)
        np.testing.assert_allclose(out.landing.enu(out.target), [-0.9042, 0.9042], atol=0.001)
        path, now = follow(self, out, center, yaw)
        self.assertTrue(out.ready, out.reason)
        back = self.launch(yaw, center, old=waiting, peer=out.record(now), calibration=config)
        follow(self, back, center, yaw, actual_peer=path[-1][1])
        self.assertTrue(back.ready, back.reason)

    def test_short_preflight_straight_drives_with_measured_peer(self):
        # The clearance needed to center the axle at the spar leaves
        # only 68 mm for a straight approach on this side of the pad.
        config = Calibration(standard_lens=True)
        center, yaw = (0.06013448, 0.64228855), math.radians(-110.68012781)
        out = self.launch(yaw, center, peer=self.wait, calibration=config)
        path, now = follow(self, out, center, yaw)
        self.assertTrue(out.ready, out.reason)
        back = self.launch(yaw, center, old=self.wait, peer=out.record(now), calibration=config)
        self.assertAlmostEqual(math.dist(back.dock[:2], back.route[-1]), 0.068, places=4)
        follow(self, back, center, yaw, actual_peer=path[-1][1])
        self.assertTrue(back.ready, back.reason)

    def test_sequential_exchange_can_reuse_the_delivery_path(self):
        """Drive A, then load its parked fix into B. Only the stopped disk is occupied."""
        config = Calibration(standard_lens=True)
        for center, heading, wait, max_distance in (
            ((0.292608, -0.588264), 150, self.wait, 3.4),
            ((0.292608, 0.4572), 356, self.wait, 1.45),
            ((0.67056, 0.762), 357, self.wait, 2.0),
            ((0.158, -0.076), 214, record(self.pad, [-0.9144, -0.9144], math.pi / 4), 1.45),
        ):
            with self.subTest(heading=heading):
                yaw = math.radians(math.remainder(-90 - heading, 360))
                out = self.launch(yaw, center, peer=wait, calibration=config)
                start_b = out.peer.copy()
                path, now = follow(self, out, center, yaw, actual_peer=start_b)
                self.assertTrue(out.ready, out.reason)
                stop_a = path[-1][1].copy()
                if heading == 356:
                    # No loop around the aircraft just to reach the north face.
                    self.assertTrue((out.landing.enu(stop_a) > 0.8).all())
                back = self.launch(yaw, center, old=wait, peer=out.record(now), calibration=config)
                self.assertLess(math.dist(back.peer, stop_a), 0.045)
                route = np.vstack([back.xy, back.route, back.dock[:2]])
                self.assertLess(np.linalg.norm(np.diff(route, axis=0), axis=1).sum(), max_distance)
                returned, _ = follow(self, back, center, yaw, actual_peer=stop_a)
                self.assertTrue(back.ready, back.reason)
                if heading in (150, 357):
                    self.assertLess(
                        min(out.landing.edge_gap(p) for _, p, _ in path + returned), EDGE_RESERVE
                    )
                if heading == 357:
                    # Exclude the shared dock. Both tracks visit the same
                    # patch of pavement, but at separate times.
                    a = np.array([p for _, p, _ in path if math.dist(p, DOCK[:2]) > 0.25])
                    b = np.array([p for _, p, _ in returned if math.dist(p, DOCK[:2]) > 0.25])
                    self.assertLess(np.min(np.linalg.norm(a[:, None] - b, axis=2)), 0.05)

    def test_short_bend_around_a_measured_stop(self):
        # Same north landing with A already parked at the former west stop.
        center, yaw = (0.292608, 0.4572), math.radians(-86)
        saved = record(self.pad, [-0.4973, 0.9042], rover=0)
        p = self.launch(
            yaw, center, old=self.wait, peer=saved, calibration=Calibration(standard_lens=True)
        )
        fixed = p.peer.copy()
        route = np.vstack([p.xy, p.route, p.dock[:2]])
        self.assertLess(np.linalg.norm(np.diff(route, axis=0), axis=1).sum(), 1.85)
        self.assertTrue(all(p.landing.enu(xy)[1] > center[1] for xy in route))
        path, _ = follow(self, p, center, yaw, actual_peer=fixed)
        self.assertTrue(p.ready, p.reason)
        self.assertTrue(all(p.landing.enu(xy)[1] > center[1] for _, xy, _ in path))

    def test_sliver_open_for_both_legs(self):
        # B used to take a long detour past the opposite fin. A can
        # leave its lane clear by backing toward the other corner.
        center, yaw = (-0.60388009, 0.55851505), math.radians(-86.81289883)
        config = Calibration(standard_lens=True)
        waiting = record(self.pad, [0.9144, 0.9144], -3 * math.pi / 4)
        out = self.launch(yaw, center, peer=waiting, calibration=config)
        self.assertLess(out.landing.enu(out.target)[0], -0.8)
        self.assertGreater(out.landing.enu(out.target)[1], 0.8)
        path, now = follow(self, out, center, yaw)
        self.assertTrue(out.ready, out.reason)
        back = self.launch(yaw, center, old=waiting, peer=out.record(now), calibration=config)
        follow(self, back, center, yaw, actual_peer=path[-1][1])
        self.assertTrue(back.ready, back.reason)

    def test_rear_pivot_with_changing_camera_bias(self):
        # The unused half of the pivot circle overlaps the wing. A small
        # change in the view must not send the rover back and forth.
        center, yaw = np.array([-0.62956, 0.57153]), math.radians(90.519)
        start = center + planar_rotation(yaw) @ [0.375, -0.356]
        old = record(self.pad, start, math.remainder(yaw + 2.79, math.tau))
        parked = record(self.pad, [-0.8642, -0.8642], rover=0)
        back = self.launch(
            yaw, center, old=old, peer=parked, calibration=Calibration(standard_lens=True)
        )

        def changing_bias(_pilot, observation):
            stamp, point, angle, ids = observation
            point[0] += 0.006 if angle > 2.51 else -0.006
            return stamp, point, angle, ids

        follow(self, back, center, yaw, glitch=changing_bias, offset=(0.008, 0, 0))
        self.assertTrue(back.ready, back.reason)

    def test_oblique_parking_view_finds_a_second_print(self):
        center, yaw = (0.5557312, -0.5613936), math.radians(84.9661022)
        p = self.launch(yaw, center, calibration=Calibration(standard_lens=True))
        angles = []

        def fin_only_at_center(pilot, fix):
            if pilot.phase != "settle":
                return fix
            stamp, base, angle, _ = fix
            xy = base[:2] + SPAR_OFFSET
            off = math.remainder(angle - math.atan2(-xy[1], -xy[0]), math.tau)
            angles.append(off)
            fin = 26 if xy[1] > 0 else 27
            ids = [fin, 21] if off < -0.40 else [fin]
            return stamp, base, angle, ids

        follow(self, p, center, yaw, glitch=fin_only_at_center)
        self.assertTrue(p.ready, p.reason)
        self.assertLess(min(angles), -0.40)

    def test_short_forecast_includes_error_at_a_regular_parking_gap(self):
        # A stop can have room at the aircraft but still need to be very
        # accurate to leave the passage around the fin open for capture.
        p = self.launch(
            math.radians(-110.68012781),
            (0.06013448, 0.64228855),
            peer=self.wait,
            calibration=Calibration(standard_lens=True),
        )
        self.assertGreaterEqual(p.park_gap_m, 0.35)
        radius = np.linalg.norm(p.target)
        aim = math.atan2(-p.target[1], -p.target[0])
        for miss, stale in [(0.016, False), (0.032, True)]:
            point = p.target * (1 - miss / radius)
            self.assertFalse(p.guidance(p.storage, *point, aim, *p.target, True, stale, p.command))

    def test_first_survey_pair_after_a_long_scan(self):
        # The first sighting can arrive more than 1.5 s after the start.
        # A borderline fix may only brake and wait for a stationary pair.
        center, yaw = (0, -0.48), -math.pi / 2
        heading = math.atan2(-0.48 - 0.9144, -0.9144)
        waiting = record(self.pad, [0.9144, 0.9144], heading)
        p = self.launch(yaw, center, old=waiting)
        for tick in range(15):
            now = 1 + tick / 10
            p.step(now, [0, 0], 0, aircraft(center, yaw, now), None)
        self.assertEqual(p.phase, "acquire")
        turn = math.radians(-2)
        xy = planar_rotation(turn) @ p.xy + [0, 0.045]
        self.assertLess(p.landing.edge_gap(xy), EDGE_RESERVE)
        fix = (2_500_000_000, np.r_[xy - SPAR_OFFSET, -0.0644], p.yaw + turn, [20, 21])
        self.assertEqual(p.step(2.5, [0, 0], 0, aircraft(center, yaw, 2.5), fix), (0, 0))
        self.assertEqual(p.phase, "acquire")
        for tick in range(1, 17):
            now = 2.5 + tick / 10
            self.assertEqual(p.step(now, [0, 0], 0, aircraft(center, yaw, now), None), (0, 0))
        self.assertEqual(p.phase, "hold")

    def test_last_staging_point_is_on_the_surveyed_pad(self):
        # A staging point with only 1 mm beyond the live edge limit
        # cannot use the full 7 mm steering bias away from the spar.
        config = Calibration(standard_lens=True)
        center, yaw = (-0.67766789, 0.28039000), math.radians(31.93687138)
        out = self.launch(yaw, center, peer=self.wait, calibration=config)
        path, now = follow(self, out, center, yaw)
        self.assertTrue(out.ready, out.reason)
        back = self.launch(yaw, center, old=self.wait, peer=out.record(now), calibration=config)
        room = back.landing.edge_gap(back.route[-1]) - EDGE_RESERVE
        self.assertGreaterEqual(room, 0.025)
        self.assertLess(room, 0.030)
        follow(self, back, center, yaw, actual_peer=path[-1][1])
        self.assertTrue(back.ready, back.reason)

    def test_first_landing_reserves_room_for_capture_swing(self):
        # Two first landings whose heading error used most of the next
        # pivot allowance. Both have deeper corners, one reached by
        # tracking a wing on the very short reverse.
        config = Calibration(standard_lens=True)
        for center, yaw, target in [
            ((-0.1060, -0.6992), 2.6303, (0.8642, -0.8642)),
            ((-0.6173, -0.2618), 0.2073, (-0.9042, -0.9042)),
        ]:
            with self.subTest(center=center):
                p = self.launch(yaw, center, calibration=config)
                np.testing.assert_allclose(p.landing.enu(p.target), target, atol=0.001)
                follow(self, p, center, yaw)
                self.assertTrue(p.ready, p.reason)

    def test_parking_around_a_peer_cutting_across_the_perimeter(self):
        # B occupies the old lane. A may park out in the reserve or
        # pass a fin to reach the other face before B starts moving.
        calibration = Calibration(standard_lens=True)
        for east, north, yaw_deg, sign, goal in [
            (0.31180624, -0.61631103, 74.3153144, -1, (1.0942, -1.0942)),
            (-0.25443584, -0.62287526, 107.4621512, 1, (-0.9144, 0.9144)),
            (0.65498217, 0.25801965, 158.6595594, 1, (-0.9144, 0.9144)),
        ]:
            with self.subTest(east=east):
                center = (east, north)
                yaw = math.radians(yaw_deg)
                waiting = record(self.pad, [sign * 0.9144, -0.9144], math.atan2(1, -sign))
                out = self.launch(yaw, center, peer=waiting, calibration=calibration)
                np.testing.assert_allclose(out.landing.enu(out.target), goal, atol=1e-4)
                self.assertGreaterEqual(out.landing.edge_gap(out.target), 0.024)
                path, now = follow(self, out, center, yaw, actual_peer=out.peer)
                self.assertTrue(out.ready, out.reason)
                back = self.launch(
                    yaw, center, old=waiting, peer=out.record(now), calibration=calibration
                )
                follow(self, back, center, yaw, actual_peer=path[-1][1])
                self.assertTrue(back.ready, back.reason)

    def test_capture_rolls_into_a_short_final_straight(self):
        # The rear cannot swing through the last pivot at the edge.
        # Changes in camera range should not make the turns alternate.
        calibration = Calibration(standard_lens=True)
        waiting = record(self.pad, [0.9144, -0.9144], 3 * math.pi / 4)
        for east, north, yaw_deg, length in [
            (0.654982168, 0.258019652, 158.65955944, 0.061),
            (0.637062947, 0.351673299, 161.98613397, 0.068),
        ]:
            with self.subTest(east=east):
                center = (east, north)
                yaw = math.radians(yaw_deg)
                out = self.launch(yaw, center, peer=waiting, calibration=calibration)
                path, now = follow(self, out, center, yaw, actual_peer=out.peer)
                self.assertTrue(out.ready, out.reason)
                back = self.launch(
                    yaw, center, old=waiting, peer=out.record(now), calibration=calibration
                )
                self.assertAlmostEqual(math.dist(back.dock[:2], back.route[-1]), length, places=4)
                follow(self, back, center, yaw, actual_peer=path[-1][1])
                self.assertTrue(back.ready, back.reason)

    def test_round_fin_when_first_corner_is_nearly_edge_on(self):
        # The short turn to the northwest leaves the camera looking
        # down the span. Drive around the fin to the southeast and
        # require a fresh rear-side fix before handing off.
        center, yaw = (-0.62771908, -0.60402830), math.radians(-0.56280071)
        waiting = record(self.pad, [0.9144, 0.9144], -3 * math.pi / 4)
        with self.assertRaises(ValueError):
            self.launch(yaw, center, peer=waiting)
        config = Calibration(standard_lens=True)
        out = self.launch(yaw, center, peer=waiting, calibration=config)
        self.assertTrue(out.transit_delivery)
        self.assertLess(out.reverse_switch, -0.31)
        self.assertGreater(len(out.route), 1)
        np.testing.assert_allclose(out.landing.enu(out.target), [0.9144, -0.9144], atol=1e-4)
        path, now = follow(self, out, center, yaw, actual_peer=out.peer)
        self.assertTrue(out.ready, out.reason)
        self.assertEqual(out.record(now)["parking_face"], "rear")
        self.assertGreaterEqual(len(out.record(now)["tag_ids"]), 2)
        self.assertGreaterEqual(min(airframe_gap(xy) for _, xy, _ in path), 0.030)
        self.assertGreaterEqual(min(out.landing.edge_gap(xy) for _, xy, _ in path), 0.10)
        back = self.launch(yaw, center, old=waiting, peer=out.record(now), calibration=config)
        follow(self, back, center, yaw, actual_peer=path[-1][1])
        self.assertTrue(back.ready, back.reason)

    def test_deliver_first_even_when_the_wing_blocks_pickup(self):
        # Plane center in feet, heading clockwise from north. B is
        # waiting northwest. Crossing routes are separated in time.
        setup = Calibration(standard_lens=True)
        for east, north, heading, target in (
            (3.69, -0.05, 356.7, (0.7842, 0.7842)),
            (3.34, -1.86, 289, (0.8642, 0.8642)),
            (1.47, -1.40, 174, (0.8642, -0.8642)),
            (-1.65, 2.17, 164, (-0.9042, -0.9042)),
            (-1.65, 2.17, 225, (-0.8642, -0.8642)),
            (-2.62, 0.27, 298.6, (0.8642, 0.8642)),
        ):
            with self.subTest(heading=heading):
                pos = np.array([east, north]) * 0.3048
                yaw = math.radians(math.remainder(-90 - heading, 360))
                out = self.launch(yaw, pos, peer=self.wait, calibration=setup)
                self.assertEqual(out.delivery_only, heading == 225)
                np.testing.assert_allclose(out.landing.enu(out.target), target, atol=1e-4)
                with self.assertRaisesRegex(ValueError, "confirmed delivery"):
                    out.record(1)
                path, now = follow(self, out, pos, yaw, actual_peer=out.peer)
                self.assertTrue(out.ready, out.reason)
                file = out.save(now, self.folder.name)
                saved = json.loads(file.read_text())
                actual = out.landing.enu(path[-1][1])
                self.assertLess(math.dist(actual, saved["parked_enu_m"]), 0.02)
                if heading == 225:
                    with self.assertRaisesRegex(ValueError, "No clear approach"):
                        self.launch(yaw, pos, old=self.wait, peer=saved, calibration=setup)
                    self.assertEqual(json.loads(file.read_text()), saved)
                    continue
                if heading == 298.6:
                    self.assertTrue(out.transit_delivery)
                    self.assertEqual(saved["parking_face"], "rear")
                back = self.launch(yaw, pos, old=self.wait, peer=saved, calibration=setup)
                follow(self, back, pos, yaw, actual_peer=path[-1][1])
                self.assertTrue(back.ready, back.reason)

    def test_one_delayed_wing_outlier_cannot_renew_odometry_at_the_rim(self):
        a = self.launch(calibration=Calibration(standard_lens=True))
        a.transit_delivery, a.phase, a.edge_floor = True, "drive", 0.0
        a.xy, a.yaw = np.array([-0.36, -1.112]), -math.pi / 2
        t = a.tracker
        t.dt, t.last_turn, t.last_travel = 0.1, 0.0, -0.005
        t.first_fix, t.last_fix, t.missing_m = True, 1.0, 0.05
        original = a.xy.copy()
        base = np.r_[[-0.36, -1.120] - SPAR_OFFSET, -0.0644]
        fix = (1_100_000_000, base, a.yaw, [20])
        self.assertIsNone(t.correct(a, 1.2, None, fix, 0.1))
        np.testing.assert_array_equal(a.xy, original)
        self.assertEqual((t.last_fix, t.missing_m), (1.0, 0.05))
        self.assertEqual(t.last_seen_stamp, fix[0])
        second = (1_200_000_000, base, a.yaw, [20])
        with self.assertRaisesRegex(ValueError, "crosses a clearance margin"):
            t.correct(a, 1.3, None, second, 0.1)

    def test_distant_parking_retry_requires_another_stationary_pair_window(self):
        a = self.launch(
            math.radians(111.432593),
            (0.5053764, 1.2192),
            peer=self.wait,
            calibration=Calibration(standard_lens=True),
        )
        a.xy = a.target - [0.0, 0.08]
        a.yaw = math.atan2(-a.xy[1], -a.xy[0])
        a.delivery.samples.append(None)
        t = a.tracker
        self.assertFalse(t.pivot_for_stop(a, a.target + [0.0, 0.08]))
        self.assertTrue(t.pivot_for_stop(a, a.xy))
        self.assertFalse(a.delivery.samples)
        self.assertIsNone(t.last_pair)
        self.assertFalse(t.pivot_for_stop(a, a.xy))
        with self.assertRaisesRegex(ValueError, "No confirmed delivery stop"):
            a.record(10.0)

    def test_side_exit_when_the_straight_stop_cannot_clear_the_dock(self):
        # Full-pad draw 8341. B cannot return. A has less than 1 mm
        # to the north edge, but pivoting away from it opens a path.
        center = (-0.3714968265, 0.8684268012)
        yaw = math.radians(-63.439725386)
        config = Calibration(standard_lens=True)
        a = self.launch(yaw, center, peer=self.wait, calibration=config)
        self.assertTrue(a.delivery_only)
        self.assertLess(a.landing.edge_gap(a.xy), 0.001)
        self.assertGreaterEqual(math.dist(a.target, a.dock[:2]), 0.206)
        self.assertGreater(abs(a.target[1]), 0.19)
        self.assertGreaterEqual(a.landing.edge_gap(a.target), 0)
        with self.assertRaisesRegex(ValueError, "confirmed delivery"):
            a.record(1.0)

        # Draw 39 offers only short exits. Stay with the straight stop
        # when a lateral move would still leave A in front of the dock.
        center = (-0.9487597935, 0.8171515550)
        yaw = math.radians(-55.713634221)
        a = self.launch(yaw, center, peer=self.wait, calibration=config)
        self.assertTrue(a.delivery_only)
        self.assertLess(abs(a.target[1]), 0.035)
        self.assertGreater(a.landing.edge_gap(a.target), 0.002)

    def test_edge_landings_can_stop_short_of_a_blind_diagonal(self):
        # Random-pad edge placements 354, 469 and 513. The far corner
        # lost the prints. Check the new view and both drives, including
        # B's final pivot around the *recorded* park.
        config = Calibration(standard_lens=True)
        for east, north, yaw_deg in (
            (0.863528875, 1.2192, 131.049978),
            (1.2192, -0.844479582, 41.055066),
            (1.2192, 0.954121691, -28.447986),
        ):
            with self.subTest(yaw=yaw_deg):
                center, yaw = (east, north), math.radians(yaw_deg)
                a = self.launch(yaw, center, peer=self.wait, calibration=config)
                self.assertFalse(a.delivery_only)
                self.assertLess(math.hypot(*a.target), 2.0)
                self.assertGreater(math.dist(a.target, a.dock[:2]), 0.35)
                path, now = follow(self, a, center, yaw, actual_peer=a.peer)
                self.assertTrue(a.ready, a.reason)
                saved = a.record(now)
                b = self.launch(yaw, center, old=self.wait, peer=saved, calibration=config)
                if math.hypot(*b.xy) > 2.45:
                    # The far diagonal puts B outside this fixture's normal
                    # tag range. No blind escape is allowed. Run the drive
                    # again with a visible pair, as in the rendered lens test.
                    scan, _ = follow(self, b, center, yaw, actual_peer=path[-1][1])
                    self.assertEqual(b.reason, "Cannot reacquire aircraft from parked pose")
                    self.assertTrue(all(phase in ("acquire", "hold") for phase, _, _ in scan))
                    b = self.launch(yaw, center, old=self.wait, peer=saved, calibration=config)
                follow(self, b, center, yaw, actual_peer=path[-1][1], tag_range=2.85)
                self.assertTrue(b.ready, b.reason)

    def test_measured_clearing_stop_beside_the_wing(self):
        # A parked beside the spar with 30 mm of space. B can drive
        # straight in. A footprint actually touching the wing still fails.
        config = Calibration(standard_lens=True)
        waiting = record(self.pad, [-0.90, 0], 0)
        for x in (-0.280, -0.275):
            saved = record(self.pad, [x, 0.39], rover=0)
            b = self.launch(old=waiting, peer=saved, calibration=config)
            follow(self, b, (0, 0), 0, actual_peer=b.peer)
            self.assertTrue(b.ready, b.reason)
        with self.assertRaisesRegex(ValueError, "Parked rover overlaps"):
            self.launch(
                old=waiting, peer=record(self.pad, [-0.245, 0.39], rover=0), calibration=config
            )

    def test_last_exit_still_requires_room_at_release(self):
        config = Calibration(standard_lens=True)
        center, yaw = (-0.66493255, -0.28578079), math.radians(10.00195172)
        p = self.launch(yaw, center, calibration=config)
        self.assertAlmostEqual(p.reverse_switch, -0.286, places=5)
        self.assertTrue((abs(p.landing.enu(p.target)) > 0.90).all())
        follow(self, p, center, yaw)
        self.assertTrue(p.ready, p.reason)
        # Enter the preference band, then test an actual overhang.
        tight = center[0] - 0.030, center[1]
        p = self.launch(yaw, tight, calibration=config)
        path, _ = follow(self, p, tight, yaw)
        self.assertTrue(p.ready, p.reason)
        self.assertLess(min(p.landing.edge_gap(xy) for _, xy, _ in path), EDGE_RESERVE)
        with self.assertRaisesRegex(ValueError, "reverse"):
            self.launch(yaw, (center[0] - 0.20, center[1]), calibration=config)

    def test_staging_at_the_diagonal_edge(self):
        # With this heading the 45.5 mm straight misses the moving
        # edge margin by less than 0.01 mm. Replan the shorter approach
        # from both measured stops. Keep the same dock and stop criteria.
        center, yaw = (0.22009574, 0.68621334), math.radians(-62.22373260)
        config = Calibration(standard_lens=True)
        waiting = record(self.pad, [0.9144, 0.9144], -3 * math.pi / 4)
        out = self.launch(yaw, center, peer=waiting, calibration=config)
        path, now = follow(self, out, center, yaw, actual_peer=out.peer)
        self.assertTrue(out.ready, out.reason)
        back = self.launch(yaw, center, old=waiting, peer=out.record(now), calibration=config)
        self.assertLess(back.landing.edge_gap(back.dock[:2] - [0.0455, 0]), 0.145)
        self.assertAlmostEqual(math.dist(back.route[-1], back.dock[:2]), 0.0405, places=5)
        trace, _ = follow(self, back, center, yaw, actual_peer=path[-1][1])
        self.assertTrue(back.ready, back.reason)
        self.assertGreaterEqual(min(back.landing.edge_gap(xy) for _, xy, _ in trace), 0.145)
        np.testing.assert_allclose(trace[-1][1], back.dock[:2], atol=0.020)

    def test_last_straight_inside_south_rim(self):
        # A ends in the southeast. At this landing even a 22 mm approach
        # would put B's rear outside the pad, but a 14 mm straight fits.
        center = (-0.1644460423, -0.8542405626)
        yaw = math.radians(117.70332975)
        config = Calibration(standard_lens=True)
        waiting = record(self.pad, [0.9144, 0.9144], -3 * math.pi / 4)
        out = self.launch(yaw, center, peer=waiting, calibration=config)
        np.testing.assert_allclose(out.landing.enu(out.target), [0.9042, -0.9042], atol=1e-5)
        self.assertAlmostEqual(out.reverse_speed, 0.012, places=5)
        self.assertAlmostEqual(out.reverse_switch, -0.282, places=5)
        path, _ = follow(self, out, center, yaw, offset=(0, 0.018, 0), actual_peer=out.peer)
        self.assertTrue(out.ready, out.reason)
        self.assertGreater(min(out.landing.edge_gap(xy) for _, xy, _ in path), 0)
        parked = record(self.pad, out.landing.enu(out.target), rover=0)
        back = self.launch(yaw, center, old=waiting, peer=parked, calibration=config)
        self.assertLess(back.landing.edge_gap(back.dock[:2] - [0.022, 0]), 0)
        self.assertAlmostEqual(math.dist(back.route[-1], back.dock[:2]), 0.014, places=5)
        self.assertGreater(back.landing.edge_gap(back.route[-1]), 0)
        self.assertLess(back.landing.edge_gap(back.route[-1]), 0.005)

    def test_exchange_can_use_the_last_capture_pass_before_release(self):
        # The approach at the dock's own wing gap was available to B
        # after A parked but the exchange forecast never tested it.
        center, yaw = (-0.7239261268, -0.6736857215), math.radians(16.09537588)
        config = Calibration(standard_lens=True)
        waiting = record(self.pad, [0.9144, 0.9144], -3 * math.pi / 4)
        out = self.launch(yaw, center, peer=waiting, calibration=config)
        east, north = out.landing.enu(out.target)
        self.assertLess(max(east, north), -1.0)
        parked = record(self.pad, [east, north], math.pi / 4, rover=0)
        back = self.launch(yaw, center, old=waiting, peer=parked, calibration=config)
        self.assertGreater(len(back.route), 1)
        self.assertGreaterEqual(back.landing.edge_gap(back.route[-1]), 0)

    def test_recheck_corner_cut_at_smallest_approach_margin(self):
        # The front corner and the pad edge close the wider corridor.
        # The fast blockage test must use the same width as A*.
        center, yaw = (0.1582516605, 0.5813845431), math.radians(-99.464401826)
        config = Calibration(standard_lens=True)
        waiting = record(self.pad, [-0.9144, -0.9144], math.pi / 4)
        out = self.launch(yaw, center, peer=waiting, calibration=config)
        path, now = follow(self, out, center, yaw, actual_peer=out.peer)
        self.assertTrue(out.ready, out.reason)
        back = self.launch(yaw, center, old=waiting, peer=out.record(now), calibration=config)
        self.assertGreater(len(back.route), 1)
        trace, _ = follow(self, back, center, yaw, actual_peer=path[-1][1])
        self.assertTrue(back.ready, back.reason)
        self.assertGreaterEqual(
            min(airframe_gap(xy) for phase, xy, _ in trace if phase == "transit"), 0.065
        )

    def test_capture_from_measured_stop_near_an_edge(self):
        # A measured parking position can be a centimeter closer to
        # the edge than the intended stop. Check the first pivot
        # after locking the camera instead of assuming a full circle.
        config = Calibration(standard_lens=True)
        waiting = record(self.pad, [-0.9642, 0.9144], -math.pi / 4)
        back = self.launch(old=waiting, calibration=config)
        path, _ = follow(self, back, (0, 0), 0)
        self.assertTrue(back.ready, back.reason)
        self.assertGreaterEqual(min(back.landing.edge_gap(xy) for _, xy, _ in path), 0.145)
        # Stopped in the strip, with only 5.2 mm between the disk and edge.
        close = record(self.pad, [-1.114, 0.9144], -math.pi / 4)
        back = self.launch(old=close, calibration=config)
        path, _ = follow(self, back, (0, 0), 0)
        self.assertTrue(back.ready, back.reason)
        self.assertLess(back.landing.edge_gap(path[0][1]), 0.006)
        outside = record(self.pad, [-1.13, 0.9144], -math.pi / 4)
        with self.assertRaisesRegex(ValueError, "outside"):
            self.launch(old=outside, calibration=config)

    def test_short_reverse_uses_the_near_corner(self):
        # A longer fixed reverse blocks the only turn away from this edge.
        center, yaw = (0.74394801, 0.35658123), math.radians(-137.26877918)
        out = self.launch(yaw, center, calibration=Calibration(standard_lens=True))
        self.assertAlmostEqual(out.reverse_switch, -0.291, places=4)
        np.testing.assert_allclose(out.landing.enu(out.target), [0.8642, 0.8642], atol=0.001)
        follow(self, out, center, yaw)
        self.assertTrue(out.ready, out.reason)

    def test_close_staging_survives_a_measured_exchange(self):
        # Space for the standard 120 mm staging leg is missing in both cases.
        config = Calibration(standard_lens=True)
        center, yaw = (-0.47244928, 0.64966514), math.radians(-81.74985087)
        back = self.launch(yaw, center, old=self.wait, calibration=config)
        self.assertAlmostEqual(math.dist(back.dock[:2], back.route[-1]), 0.0455, places=4)
        follow(self, back, center, yaw)
        self.assertTrue(back.ready, back.reason)

        center, yaw = (0.52079224, 0.72010176), math.radians(-50.66501722)
        waiting = record(self.pad, [-0.9144, -0.9144], math.pi / 4)
        out = self.launch(yaw, center, peer=waiting, calibration=config)
        path, now = follow(self, out, center, yaw, actual_peer=out.peer)
        self.assertTrue(out.ready, out.reason)
        back = self.launch(yaw, center, old=waiting, peer=out.record(now), calibration=config)
        self.assertAlmostEqual(math.dist(back.dock[:2], back.route[-1]), 0.0455, places=4)
        follow(self, back, center, yaw, actual_peer=path[-1][1])
        self.assertTrue(back.ready, back.reason)

    def test_close_side_or_rear_print_cannot_start_capture(self):
        for tag, x, heading in [(20, -0.5, 0), (22, -0.5, 0), (24, 0.5, math.pi)]:
            with self.subTest(tag=tag):
                prior = record(self.pad, [x, 0.0], heading)
                p = self.launch(old=prior, calibration=Calibration(standard_lens=True))
                base = np.r_[p.xy - SPAR_OFFSET, -0.0644]
                for tick in range(6):
                    now = 1 + tick * 0.1
                    fix = (round(now * 1e9), base, p.yaw, [tag])
                    command = p.step(now, [0, 0], 0, aircraft((0, 0), 0, now), fix)
                    self.assertEqual(command, (0, 0))
                    self.assertEqual(p.phase, "acquire")
                    self.assertIsNone(p.fix)

    def test_isolated_tags_only_renew_an_existing_track(self):
        # The rover goes past the rear spar and around the fin. Mask its
        # partner when the gear side or a close wing fills the image.
        center, yaw = (0.65409946, -0.33043719), math.radians(-161.50875122)
        waiting = record(self.pad, [0.9144, -0.9144], 3 * math.pi / 4)
        # The wider lane goes past the rear spar. The standard-lens
        # shortcut sees the fin instead. Exercise both actual routes.
        for standard, expected in ((False, {20, 21, 24}), (True, {26, 21})):
            with self.subTest(standard=standard):
                self.check_isolated_tracks(center, yaw, waiting, standard, expected)

    def check_isolated_tracks(self, center, yaw, waiting, standard, expected):
        p = self.launch(yaw, center, old=waiting, calibration=Calibration(standard_lens=standard))
        observed = set()
        step = p.step

        def mask_partner(now, ticks, gyro, plane, vision):
            if vision and np.linalg.norm(p.xy) < 0.65:
                if p.phase == "acquire" and 24 in vision[3] and p.xy[0] > 0.24:
                    vision = (*vision[:3], [24])
                elif p.phase == "transit" and 20 in vision[3] and p.xy[0] < -0.24:
                    vision = (*vision[:3], [20])
            command = step(now, ticks, gyro, plane, vision)
            if p.fix is not None and len(vision[3]) == 1:
                observed.update(vision[3])
            return command

        p.step = mask_partner
        follow(self, p, center, yaw)
        self.assertTrue(p.ready, p.reason)
        self.assertTrue(expected.issubset(observed), observed)

    def test_unbounded_search_does_not_allow_blind_capture(self):
        p = self.launch(pos=(0.93, -0.71), old=self.wait)
        self.assertGreater(np.linalg.norm(p.xy), 2.35)
        path, _ = follow(self, p, (0.93, -0.71), 0, loss={"acquire"})
        self.assertEqual(p.phase, "hold")
        self.assertNotIn("transit", [q[0] for q in path])
        for field in ("vision_range_m", "capture_range_m"):
            for limit in (-1, math.nan, math.inf):
                with self.assertRaises(ValueError):
                    self.launch(calibration=Calibration(**{field: limit}))

    def test_bearing_does_not_consume_first_position_fix(self):
        # At this corner the fin can enter view before the wing. The
        # record from the previous landing is off by more than 100 mm.
        for first, offset, accepted in [
            ([26], 0.11, True),
            ([26], 0.145, False),
            ([20, 26], 0.11, False),
        ]:
            p = self.launch(old=self.wait)
            start = p.xy.copy()
            for index, (ids, dx) in enumerate([(first, 0), ([20, 26], offset)]):
                now = 1 + 0.1 * index
                base = np.r_[start + [dx, 0] - SPAR_OFFSET, -0.0644]
                fix = (round(now * 1e9), base, p.yaw, ids)
                command = p.step(now, [0, 0], 0, aircraft((0, 0), 0, now), fix)
                self.assertEqual(command, (0, 0))
                if index == 0:
                    self.assertIsNotNone(p.fix)
            self.assertEqual(p.fix is not None, accepted)
            self.assertAlmostEqual(p.xy[0] - start[0], offset * 0.4 if accepted else 0.0, places=5)

    def test_distant_wing_only_allows_first_short_leg(self):
        pos = (0.68, -0.68)
        for alternate in (False, True):
            p = self.launch(pos=pos, old=self.wait)
            fixes = []

            def isolated_wing(pilot, vision):
                stamp, base, yaw, _ = vision
                tag = 22 if alternate and len(fixes) % 2 else 20
                fixes.append(stamp)
                return stamp, base, yaw, [tag]

            path, _ = follow(self, p, pos, 0, glitch=isolated_wing)
            phases = [phase for phase, _, _ in path]
            self.assertEqual(p.phase, "hold")
            self.assertNotIn("align", phases)
            self.assertNotIn("dock", phases)
            self.assertGreater(len(fixes), 5)
            if alternate:
                self.assertNotIn("transit", phases)
            else:
                # The saved pose and one repeated bearing only allow a
                # bounded first leg. A new view is required to go further.
                self.assertGreaterEqual(phases.index("transit"), 15 + 4 * 2)
                self.assertLess(math.dist(path[0][1], path[-1][1]), 0.38)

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

    def test_resolved_fin_with_warped_wing_never_counts_as_a_pair(self):
        # V2 near the right fin on the way around from the back. The
        # wing outline can bend several pixels even with a good center.
        xy, yaw = np.array([0.26, -0.73]), 2.075
        rot = planar_rotation(yaw)
        origin = xy - SPAR_OFFSET + rot @ self.camera.offset[:2]
        f = 616.0
        k = [f, 0, 400, 0, f, 300, 0, 0, 1]
        tags = []
        for tag_id in (23, 27):
            points = self.camera.all_points[tag_id]
            x, y = ((points[:, :2] - origin) @ rot).T
            z = self.camera.expected_z + self.camera.offset[2] - points[:, 2]
            pixels = np.column_stack([400 - f * y / x, 300 + f * z / x])
            tags.append(
                SimpleNamespace(
                    id=tag_id,
                    family=self.camera.family,
                    hamming=0,
                    decision_margin=60,
                    corners=[SimpleNamespace(x=u, y=v) for u, v in pixels],
                )
            )
        self.assertEqual(capture_pose(self.camera, tags, k, [], xy, yaw)[2], [23, 27])
        tags[0].corners[0].x += 6
        base, heading, ids = capture_pose(self.camera, tags, k, [], xy, yaw)
        self.assertEqual(ids, [27])
        np.testing.assert_allclose(base[:2] + SPAR_OFFSET, xy, atol=0.001)
        self.assertAlmostEqual(heading, yaw, places=3)
        with self.assertRaises(ValueError):
            capture_pose(self.camera, tags, k, [], xy + [0.06, 0], yaw)
        # A shift of the whole print, a gross outlier or a corrupted
        # fin must still fail even if the prior happens to be right.
        for corner in tags[0].corners:
            corner.y += 3
        with self.assertRaises(ValueError):
            capture_pose(self.camera, tags, k, [], xy, yaw)
        for corner in tags[0].corners:
            corner.y -= 3
        tags[0].corners[0].x += 10
        with self.assertRaises(ValueError):
            capture_pose(self.camera, tags, k, [], xy, yaw)
        tags[0].corners[0].x -= 16
        tags[1].corners[0].y += 12
        with self.assertRaises(ValueError):
            capture_pose(self.camera, tags, k, [], xy, yaw)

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

    def test_resolved_spar_just_beyond_close_range(self):
        # At the end of a diagonal capture the V2 sees just tag 21.
        # A small or inconsistent single marker still cannot guide it.
        f = 400 / math.tan(math.radians(62.2 / 2))
        k = [f, 0, 400, 0, f, 300, 0, 0, 1]
        for distance, bias in [(0.635, 0.01), (0.635, 0.075), (1.12, 0.01)]:
            xy = np.array([-distance, 0.0])
            lens = np.r_[
                xy - SPAR_OFFSET + self.camera.offset[:2],
                self.camera.expected_z + self.camera.offset[2],
            ]
            rays = self.camera.all_points[21] - lens
            self.assertGreater(np.linalg.norm(rays.mean(axis=0)), 0.57)
            corners = [SimpleNamespace(x=400 - y * f / x, y=300 - z * f / x) for x, y, z in rays]
            detection = SimpleNamespace(
                family=self.camera.family, id=21, hamming=0, decision_margin=60, corners=corners
            )
            args = self.camera, [detection], k, [], xy - [bias, 0], 0.0
            if distance == 0.635 and bias == 0.01:
                base, h, ids = capture_pose(*args)
                self.assertEqual(ids, [21])
                self.assertLess(abs(h), 0.01)
                self.assertLess(math.dist(base[:2] + SPAR_OFFSET, xy), 0.001)
            else:
                with self.assertRaisesRegex(ValueError, "Unreliable single spar"):
                    capture_pose(*args)

    def test_pixel_rounding_of_a_distant_pair_does_not_move_a_stationary_axle(self):
        # Round each corner to the nearest pixel with an initially
        # correct position. Check a diagonal view of both faces.
        for delivery, x, markers in [(False, 1.6, [23, 24]), (True, -1.6, [20, 21])]:
            xy = np.array([x, -1.2])
            yaw = math.atan2(-xy[1], -xy[0])
            rot = planar_rotation(yaw)
            lens = xy - SPAR_OFFSET + rot @ self.camera.offset[:2]
            f = 616.0
            intrinsics = [f, 0, 400, 0, f, 300, 0, 0, 1]
            detections = []
            for tag_id in markers:
                points = self.camera.all_points[tag_id]
                x, y = ((points[:, :2] - lens) @ rot).T
                z = self.camera.expected_z + self.camera.offset[2] - points[:, 2]
                pixels = np.column_stack([400 - f * y / x, 300 + f * z / x]).round()
                detections.append(
                    SimpleNamespace(
                        id=tag_id,
                        family=self.camera.family,
                        hamming=0,
                        decision_margin=60,
                        corners=[SimpleNamespace(x=u, y=v) for u, v in pixels],
                    )
                )
            base, heading, ids = capture_pose(
                self.camera, detections, intrinsics, [], xy, yaw, delivery=delivery
            )
            self.assertEqual(ids, markers)
            self.assertLess(math.dist(base[:2] + SPAR_OFFSET, xy), 0.01)
            self.assertLess(abs(heading - yaw), 0.01)
            # A strong prior must never mask a corrupt corner.
            detections[1].corners[0].x += 17
            with self.assertRaises(ValueError):
                capture_pose(self.camera, detections, intrinsics, [], xy, yaw, delivery=delivery)

    def test_close_single_tag_requires_resolved_edges_and_correct_face(self):
        for tag_id, x, yaw, minimum in [(24, 0.5, math.pi, 40), (20, -0.5, 0, 22)]:
            with self.subTest(tag=tag_id):
                points = self.camera.all_points[tag_id]
                xy = np.array([x, points[:, 1].mean() + SPAR_OFFSET[1]])
                rot = planar_rotation(yaw)
                lens = xy - SPAR_OFFSET + rot @ self.camera.offset[:2]
                forward, left = ((points[:, :2] - lens) @ rot).T
                down = self.camera.expected_z + self.camera.offset[2] - points[:, 2]
                image = np.column_stack([-left / forward, down / forward])
                shortest = np.linalg.norm(image - np.roll(image, 1, axis=0), axis=1).min()
                for size in (minimum - 1, minimum + 1):
                    f = size / shortest
                    k = [f, 0, 400, 0, f, 300, 0, 0, 1]
                    marker = SimpleNamespace(
                        id=tag_id,
                        family=self.camera.family,
                        hamming=0,
                        decision_margin=60,
                        corners=[SimpleNamespace(x=400 + f * u, y=300 + f * v) for u, v in image],
                    )
                    args = self.camera, [marker], k, [], xy, yaw
                    if size < minimum:
                        with self.assertRaises(ValueError):
                            capture_pose(*args)
                        continue
                    base, heading, used = capture_pose(*args)
                    self.assertEqual(used, [tag_id])
                    self.assertLess(math.dist(base[:2] + SPAR_OFFSET, xy), 0.001)
                    self.assertLess(abs(math.remainder(heading - yaw, math.tau)), 0.001)
                    with self.assertRaises(ValueError):
                        capture_pose(self.camera, [marker], k, [], -xy, yaw)

    def test_isolated_wing_at_long_range_only_supplies_bearing(self):
        for distance in (0.9, 2.1, 3.1):
            xy = np.array([-distance, 0.0])
            lens = np.r_[
                xy - SPAR_OFFSET + self.camera.offset[:2],
                self.camera.expected_z + self.camera.offset[2],
            ]
            delta = self.camera.all_points[20] - lens
            corners = [
                SimpleNamespace(x=640 - y * self.k[0] / x, y=480 - z * self.k[4] / x)
                for x, y, z in delta
            ]
            detection = SimpleNamespace(
                family=self.camera.family, id=20, hamming=0, decision_margin=60, corners=corners
            )
            args = self.camera, [detection], self.k, [], xy + [0.015, 0.01], 0.08
            if distance == 2.1:
                base, h, ids = capture_pose(*args)
                self.assertEqual(ids, [20])
                self.assertLess(abs(h), 0.025)
                self.assertLess(math.dist(base[:2] + SPAR_OFFSET, xy), 0.025)
            else:
                with self.assertRaises(ValueError):
                    capture_pose(*args)

    def test_large_fin_recovers_when_record_overestimates_range(self):
        f = 400 / math.tan(math.radians(62.2 / 2))
        k = [f, 0, 400, 0, f, 300, 0, 0, 1]
        for sign, tag in ((1, 26), (-1, 27)):
            heading = -sign * math.pi / 2
            xy = np.array([-0.048, sign * 1.13])
            rotation = planar_rotation(heading)
            lens = np.r_[
                xy - SPAR_OFFSET + rotation @ self.camera.offset[:2],
                self.camera.expected_z + self.camera.offset[2],
            ]
            points = self.camera.all_points[tag] - lens
            forward, left = (points[:, :2] @ rotation).T
            corners = [
                SimpleNamespace(x=x, y=y)
                for x, y in zip(400 - left * f / forward, 300 - points[:, 2] * f / forward)
            ]
            detection = SimpleNamespace(
                family=self.camera.family, id=tag, hamming=0, decision_margin=60, corners=corners
            )
            prior = xy + [0, sign * 0.065]
            base, h, ids = capture_pose(self.camera, [detection], k, [], prior, heading)
            self.assertEqual(ids, [tag])
            self.assertLess(abs(h - heading), 0.01)
            self.assertLess(math.dist(base[:2] + SPAR_OFFSET, xy), 0.01)

    def test_distant_fin_uses_bearing_and_rejects_small_tags(self):
        for sign, tag in ((1, 26), (-1, 27)):
            heading = -sign * math.pi / 2
            for distance in (2.05, 2.42, 2.85):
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
                case.assertGreaterEqual(airframe_gap(path[-1][1]), outgoing.park_gap_m, seed)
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
