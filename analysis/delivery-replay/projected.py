"""Sensor-level stress tests for the two-rover exchange on a horizontal landing pad."""

import argparse
import csv
import json
import math
from collections import Counter, deque
from itertools import product
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace

import cv2
import numpy as np
from autopark import (
    PACKAGE,
    RELEASE,
    Calibration,
    FrontCamera,
    build_drive,
    example_survey,
    load_tag_map,
    planar_rotation,
    prepare,
    telemetry,
)
from exchange import fixture

# isort: split
from payload.capture import capture_pose
from payload.dlz import HALF_PLANE, ROVER_RADIUS, SIDE_M, SPAR_OFFSET, airframe_gap, direction
from payload.permission import check_release_fit, inside_pad
from payload.tag_detector import Detector
from payload.tag_image import band, detect


class Lens:
    def __init__(self, name, width):
        self.model = FrontCamera(
            load_tag_map(PACKAGE / "config/aircraft_apriltag_map.yaml"), [0.058, 0, 0.05]
        )
        fov, self.height = (62.2, width * 3 // 4) if name == "v2" else (66, width * 9 // 16)
        self.f = width / 2 / math.tan(math.radians(fov / 2))
        self.k = [self.f, 0, width / 2, 0, self.f, self.height / 2, 0, 0, 1]
        self.width = width
        self.start, self.end = band(self.height, self.k)

    def image(self, xy, heading, rng, noisy):
        camera = self.model
        rotation = planar_rotation(heading)
        lens = np.r_[
            xy - SPAR_OFFSET + rotation @ camera.offset[:2], camera.expected_z + camera.offset[2]
        ]
        detections = []
        fins = []
        for tag, points in camera.all_points.items():
            delta = points - lens
            forward, left = (delta[:, :2] @ rotation).T
            ray = delta.mean(axis=0)
            if forward.min() < 0.065 or camera.normals[tag] @ ray < 0.12 * np.linalg.norm(ray):
                continue
            pixels = np.array(
                [
                    self.width / 2 - left * self.f / forward,
                    self.height / 2 - delta[:, 2] * self.f / forward,
                ]
            ).T
            if (pixels < 3).any() or (pixels > [self.width - 3, self.height - 3]).any():
                continue
            size = np.linalg.norm(pixels - np.roll(pixels, 1, axis=0), axis=1).min()
            if size < 12:
                continue
            output = detections
            if pixels[:, 1].min() < self.start + 3 or pixels[:, 1].max() > self.end - 3:
                if tag not in (26, 27) or size < 64:
                    continue
                output = fins
            if noisy:
                if rng.random() < 0.035:
                    continue
                pixels += rng.normal(0, 0.30, pixels.shape)
            output.append(
                SimpleNamespace(
                    id=tag,
                    family=camera.family,
                    hamming=0,
                    decision_margin=60.0,
                    corners=[SimpleNamespace(x=x, y=y) for x, y in pixels],
                )
            )
        return detections or fins


PRINTS = Path(__file__).resolve().parents[2] / "gz-models/models/AprilTag36h11"


class PrintCamera(Lens):
    """Use projected corners only to draw a frame. The estimator receives detected pixels."""

    def __init__(self, camera, width=800):
        super().__init__(camera, width)
        # Draw every in-frame print. Let the real detector choose its crop.
        self.start, self.end = 0, self.height
        self.detector = Detector(families="tag36h11", quad_decimate=1.0)
        self.tiles = {}
        for tag in range(20, 28):
            image = cv2.imread(str(PRINTS / f"tag36h11_{tag:05d}.png"), cv2.IMREAD_GRAYSCALE)
            if image is None:
                raise FileNotFoundError(f"Missing print for tag {tag}")
            self.tiles[tag] = cv2.resize(image, (200, 200), interpolation=cv2.INTER_NEAREST)
        # Black/white boundary in native detector order, inside the white print margin.
        self.square = np.float32([[180, 20], [20, 20], [20, 180], [180, 180]]) - 0.5

    def image(self, xy, heading, rng, noisy):
        frame = np.full((self.height, self.width), 166, np.uint8)
        for tag in super().image(xy, heading, rng, noisy):
            corners = np.float32([[p.x, p.y] for p in tag.corners])
            cv2.warpPerspective(
                self.tiles[tag.id],
                cv2.getPerspectiveTransform(self.square, corners),
                (self.width, self.height),
                dst=frame,
                borderMode=cv2.BORDER_TRANSPARENT,
            )
        return list(detect(self.detector, frame, self.k))


def difference(angle):
    return math.remainder(angle, math.tau)


def motion(pilot, lens, xy, heading, center, yaw, actual_peer, rng, args, truth, minima=None):
    """Integrate a two-track vehicle, then project the corners at the shutter time."""
    # Only the motion model sees the actual track response and encoder resolution.
    radius, track, axle, counts = args.plant_geometry
    scale = rng.uniform(0.975, 1.025, 2) if args.noise else np.ones(2)
    bias = rng.uniform(-0.008, 0.008) if args.noise else 0.0
    ticks = np.zeros(2)
    speed = np.zeros(2)
    start = 10 if not pilot.returning else 60
    shutter = start + (rng.random() if args.noise else 0) / args.fps
    queue = deque()
    missed = 0
    if minima is None:
        minima = {}

    def clearance(point):
        # Scoring only. Neither the surveyed true pose nor the simulated
        # obstacle is available to the pilot while driving.
        wing = airframe_gap(point)
        rim = pilot.landing.survey.edge_gap(truth(point))
        peer = math.dist(point, actual_peer) if actual_peer is not None else math.inf
        minima["min_frame_m"] = min(minima.get("min_frame_m", math.inf), wing)
        minima["min_edge_m"] = min(minima.get("min_edge_m", math.inf), rim)
        if actual_peer is not None:
            minima["min_peer_m"] = min(minima.get("min_peer_m", math.inf), peer)
        return min(wing, rim, peer - pilot.peer_floor)

    # Include the initial footprint, even if the first command moves it
    # clear. Crossing the hatched band is distinct from a physical overhang.
    guard = previous_margin = clearance(xy)
    for i in range(1120):
        now = start + i / 10
        prev = now - 0.1
        left, right = speed * scale
        gyro = (right - left) * radius / track

        def advance(dt):
            new = difference(heading + gyro * dt)
            point = xy + (direction(heading) - direction(new)) * axle
            return point + direction(heading + gyro * dt / 2) * dt * (
                left + right
            ) * radius / 2, new

        while shutter <= now + 1e-9:
            point, angle = advance(max(0, shutter - prev))
            tags = lens.image(point, angle, rng, args.noise)
            queue.append((shutter, tags))
            shutter += 1 / args.fps
        # A pivot can clear both endpoints yet cross a margin between
        # control ticks. Subsample every 25 ms whenever the previous
        # clearance is within one step of the boundary. The distance
        # bound includes motion around the offset driven axle.
        step_bound = 0.1 * (abs(left + right) * radius * 0.5 + abs(gyro) * axle)
        if previous_margin < step_bound + 0.005:
            for dt in (0.025, 0.05, 0.075):
                guard = min(guard, clearance(advance(dt)[0]))
        xy, heading = advance(0.1)
        ticks += speed * 0.1 * counts / math.tau
        packet = None
        while queue and queue[0][0] + args.delay_ms / 1000 <= now + 1e-9:
            packet = queue.popleft()
        pose = None
        age = 0
        if packet:
            stamp, tags = packet
            age = max(0, now - stamp)
            try:
                pose = (
                    round(stamp * 1e9),
                    *capture_pose(
                        lens.model,
                        tags,
                        lens.k,
                        (),
                        pilot.xy,
                        pilot.yaw,
                        delivery=pilot.front_track,
                    ),
                )
            except (ValueError, cv2.error, np.linalg.LinAlgError):
                missed += 1
        reported = telemetry(pilot.landing.survey, center, yaw, round(now * 1e9))
        speed[:] = pilot.step(now, np.rint(ticks), gyro + bias, reported, pose, age)
        previous_margin = clearance(xy)
        guard = min(guard, previous_margin)
        if guard < -1e-6 or not np.isfinite(speed).all() or max(abs(speed)) > 7.00001:
            return "unsafe clearance", xy, heading, now, guard, missed
        if pilot.phase == "hold":
            return pilot.reason, xy, heading, now, guard, missed
        if pilot.ready:
            if pilot.returning:
                error = np.r_[xy - pilot.dock[:2], difference(heading - pilot.dock[2])]
                valid = (abs(error) <= pilot.calibration.dock_tolerance).all()
            else:
                valid = (
                    airframe_gap(xy) >= pilot.park_gap_m and math.dist(xy, pilot.target) <= 0.075
                )
            return ("ready" if valid else "false completion"), xy, heading, now, guard, missed
    raise RuntimeError("Pilot did not terminate")


def reported_pose(true_center, true_yaw, args, seed):
    bias = np.random.default_rng(seed + 30000)
    center = true_center + direction(bias.uniform(-math.pi, math.pi)) * args.position_bias
    yaw = difference(true_yaw + math.radians(bias.uniform(-args.heading_error, args.heading_error)))
    return center, yaw


def calibrated_pilot(args):
    return Calibration(
        standard_lens=True, fallback_gap_m=args.fallback_gap, geometry=tuple(args.pilot_geometry)
    )


def supported_landing(rng):
    """Draw the true center right up to its yaw-dependent support limit."""
    yaw = rng.uniform(-math.pi, math.pi)
    limit = SIDE_M / 2 - 0.035 - abs(planar_rotation(yaw)) @ HALF_PLANE
    return rng.uniform(-1, 1, 2) * limit, yaw


def first_delivery(lib, folder, pad, lens, args, seed, stats):
    """Run the prior flight's ground leg. Only the saved record reaches the next pilot."""
    stats["stage"] = "prior"
    rng = np.random.default_rng(seed + 40000)
    if args.prior_supported:
        true_center, true_yaw = supported_landing(rng)
    else:
        true_center = rng.uniform(-0.12, 0.12, 2)
        true_yaw = rng.uniform(-math.pi, math.pi)
    center, yaw = reported_pose(true_center, true_yaw, args, seed + 40000)
    pilot = prepare(
        lib,
        pad,
        center,
        yaw,
        payload_id=1,
        calibration=calibrated_pilot(args),
    )
    inside_pad(pilot.landing, 0.035)
    check_release_fit(pilot.landing, pilot.dock[:2], getattr(args, "lowering_margin", 0.0))

    def truth(xy):
        return true_center + planar_rotation(true_yaw) @ xy

    release = pilot.dock.copy()
    if args.noise:
        release += rng.uniform([-0.008, -0.020, -0.05], [0.008, 0.020, 0.05])
    result, stop, angle, now, clearance, _ = motion(
        pilot, lens, release[:2], release[2], center, yaw, None, rng, args, truth
    )
    stats.update(prior_s=round(now - 10 + 0.1, 2), prior_margin_m=round(clearance, 4))
    if result != "ready":
        raise ValueError(result)
    record = json.loads(pilot.save(now, folder, attempt_id=f"prior-{seed}").read_text())
    position = truth(stop)
    stats.update(
        prior_mm=round(math.dist(position, pad.capture_position(record)) * 1000, 2),
        prior_east_m=round(position[0], 4),
        prior_north_m=round(position[1], 4),
        corner=("n" if position[1] >= 0 else "s") + ("e" if position[0] >= 0 else "w"),
        stage="plan",
    )
    return record, position, difference(true_yaw + angle)


def trial(lib, folder, pad, lens, case, args):
    seed, x, y, degrees, corner = case
    rng = np.random.default_rng(seed)
    true_center = np.array([x, y])
    true_yaw = math.radians(degrees)
    rotation = planar_rotation(true_yaw)

    def truth(xy):
        return true_center + rotation @ xy

    center, yaw = reported_pose(true_center, true_yaw, args, seed)
    stats = dict(
        seed=seed,
        x_m=x,
        y_m=y,
        yaw_deg=degrees,
        yaw_error_deg=math.degrees(difference(yaw - true_yaw)),
        corner=corner,
        aircraft_edge_m=round(
            min(
                pad.edge_gap(truth(HALF_PLANE * sign)) + ROVER_RADIUS
                for sign in ((1, 1), (-1, 1), (1, -1), (-1, -1))
            ),
            6,
        ),
        post_release=getattr(args, "post_release", False),
        detour_around_fin=None,
        a_only_plan=None,
        saved_east_m=None,
        saved_north_m=None,
        camera=args.camera,
        stage="plan",
        result="",
        drive_s=0,
        return_s=0,
        min_frame_m=None,
        min_edge_m=None,
        min_peer_m=None,
        park_mm=None,
        pad_target_mm=None,
        stop_east_m=None,
        stop_north_m=None,
        record_mm=None,
        dock_mm=None,
        heading_error_deg=None,
        margin_m=None,
        required_gap_m=None,
        target_east_m=None,
        target_north_m=None,
        delivery_waypoints=None,
        capture_waypoints=None,
    )
    if args.chain:
        stats.update(
            prior_s=None,
            prior_mm=None,
            prior_margin_m=None,
            prior_east_m=None,
            prior_north_m=None,
            corner="",
        )
    try:
        if args.chain:
            waiting, target, prior_yaw = first_delivery(lib, folder, pad, lens, args, seed, stats)
        else:
            target = np.array([(1 if "e" in corner else -1), (1 if "n" in corner else -1)]) * (
                SIDE_M / 2 - args.waiting_inset
            )
            prior_yaw = math.atan2(-target[1], -target[0])
            waiting = fixture(pad, target, prior_yaw)
        delivery = prepare(
            lib,
            pad,
            center,
            yaw,
            peer=waiting,
            calibration=calibrated_pilot(args),
        )
        if not stats["post_release"]:
            inside_pad(delivery.landing, 0.035)
        check_release_fit(
            delivery.landing, delivery.dock[:2], getattr(args, "lowering_margin", 0.0)
        )
        # B is stationary. A's opportunity to drive must not depend on
        # B finding a route beforehand. Plan B only after a measured save.
        parked = rotation.T @ (target - true_center)
        heading = difference(prior_yaw - true_yaw)
        release = delivery.dock.copy()
        if args.noise:
            if not args.chain:
                parked += rng.uniform(-0.025, 0.025, 2)
                heading = difference(heading + rng.uniform(-0.08, 0.08))
            release += rng.uniform([-0.008, -0.020, -0.05], [0.008, 0.020, 0.05])
        elif not stats["post_release"]:
            release[1] += 0.018
        stats["stage"] = "delivery"
        stats["required_gap_m"] = delivery.park_gap_m
        east, north = delivery.landing.enu(delivery.target)
        stats.update(
            target_east_m=round(east, 4),
            target_north_m=round(north, 4),
            delivery_waypoints=len(delivery.route),
            detour_around_fin=delivery.transit_delivery,
            a_only_plan=delivery.delivery_only,
        )
        minima = {}
        why, stop, angle, now, guard, _ = motion(
            delivery, lens, release[:2], release[2], center, yaw, parked, rng, args, truth, minima
        )
        stats.update({k: round(v, 6) for k, v in minima.items()})
        # Separate control error in the aircraft frame from total miss on
        # the surveyed pad. A good reverse can still miss the intended
        # corner if the aircraft reports a slightly different heading.
        actual = truth(stop)
        stats.update(
            drive_s=round(now - 10 + 0.1, 2),
            margin_m=round(guard, 4),
            park_mm=round(math.dist(stop, delivery.target) * 1000, 2),
            pad_target_mm=round(math.dist(actual, (east, north)) * 1000, 2),
            stop_east_m=round(actual[0], 4),
            stop_north_m=round(actual[1], 4),
        )
        if why != "ready":
            stats["result"] = why
            return stats
        saved = json.loads(delivery.save(now, folder).read_text())
        saved_xy = pad.capture_position(saved)
        stats.update(
            record_mm=round(math.dist(actual, saved_xy) * 1000, 2),
            saved_east_m=round(saved_xy[0], 5),
            saved_north_m=round(saved_xy[1], 5),
        )
        stats["stage"] = "handoff"
        capture = prepare(
            lib,
            pad,
            center,
            yaw,
            payload_id=1,
            parked=waiting,
            peer=saved,
            calibration=calibrated_pilot(args),
        )
        stats["stage"] = "capture"
        stats["capture_waypoints"] = len(capture.route)
        why, end, angle, now, guard, _ = motion(
            capture, lens, parked, heading, center, yaw, stop, rng, args, truth, minima
        )
        stats.update({k: round(v, 6) for k, v in minima.items()})
        stats.update(
            result=why,
            return_s=round(now - 60 + 0.1, 2),
            margin_m=round(min(stats["margin_m"], guard), 4),
            dock_mm=round(math.dist(end, RELEASE[:2]) * 1000, 2),
            heading_error_deg=round(math.degrees(angle), 2),
        )
    except ValueError as exc:
        stats["result"] = str(exc)
    return stats


def flight_rows(path):
    """Accept the compact in-repository aircraft table or the original SITL export."""
    if path.suffix.lower() == ".csv":
        with path.open(newline="", encoding="utf-8-sig") as stream:
            yield from csv.DictReader(stream)
    else:
        for row in json.loads(path.read_text()):
            yield row["flight"]


def browser_draw(seed):
    """The same 32-bit recurrence as landing_page.cjs, including the first draw."""

    def draw():
        nonlocal seed
        seed = (1664525 * seed + 1013904223) % 2**32
        return seed / 2**32

    return draw


def random_landings(count, start=0, *, edge=False):
    """Exercise the entire dial and pad with B in the northwest. Keep every miss."""
    draw = browser_draw(234515)
    half = SIDE_M / 2
    for i in range(start + count):
        east, north = (2 * draw() - 1) * half, (2 * draw() - 1) * half
        heading = draw() * 360
        if i < start:
            continue
        if edge:
            if i % 2:
                east = half if i % 4 == 1 else -half
            else:
                north = half if i % 4 == 2 else -half
        yield i, east, north, math.remainder(-90 - heading, 360), "nw"


def lab_landings(count, start=0):
    """Match the geometry sweep seed for seed, even when run in batches."""
    draw = browser_draw(5871)
    for i in range(start + count):
        yaw = math.remainder(-math.pi / 2 - math.tau * draw(), math.tau)
        extent = abs(planar_rotation(yaw)) @ HALF_PLANE
        center = (SIDE_M / 2 - 0.035 - extent) * np.array([2 * draw() - 1, 2 * draw() - 1])
        sign = ((1, 1), (-1, 1), (-1, -1), (1, -1))[i % 4]
        if i >= start:
            yield i, center, yaw, sign


def nearby_landings(poses, corner):
    """Perturb one or more planner inputs, keeping the waiting rover in place."""
    # The UI reports feet and a clockwise bearing from north. The pilot
    # expects metres and the opposite axis as a yaw from east.
    for index, (east, north, heading) in enumerate(poses, 1):
        offsets = product((0.0, -0.05, 0.05), (0.0, -0.05, 0.05), (0.0, -2.0, 2.0))
        for step, (dx, dy, dh) in enumerate(offsets):
            yield (
                index * 10000 + step,
                (east + dx) * 0.3048,
                (north + dy) * 0.3048,
                math.remainder(-90 - (heading + dh), 360),
                corner,
            )


def cases(args):
    if getattr(args, "random_pad", None):
        yield from random_landings(args.count, args.start, edge=args.random_pad == "edge")
        return
    if getattr(args, "near", None):
        yield from nearby_landings(args.near, args.corner)
        return
    if getattr(args, "lab_sweep", False):
        for seed, center, yaw, (east, north) in lab_landings(args.count, args.start):
            corner = ("n" if north > 0 else "s") + ("e" if east > 0 else "w")
            yield seed, *center, math.degrees(yaw), corner
        return
    if args.flight_metrics:
        seen = set()
        for p in flight_rows(args.flight_metrics):
            if p.get("dock_deg") in (None, ""):
                continue
            number = int(p["id"].removeprefix("run-"))
            if number < 1 or number in seen:
                raise ValueError("Each landing needs a distinct positive run number")
            seen.add(number)
            east, north, upright = (
                float(p[key]) for key in ("dx_east_m", "dy_north_m", "upright_deg")
            )
            if not all(map(math.isfinite, (east, north, upright))):
                raise ValueError("Non-finite aircraft position or heading")
            for corner, where in enumerate(("nw", "ne", "se", "sw")):
                # Apply only the observed horizontal pose to a level plane. A rejected
                # contact is useful for this stress test but can never authorize motion.
                yield (
                    number * 10 + corner,
                    east,
                    north,
                    90 - upright,
                    where,
                )
        return
    for seed in range(args.start, args.start + args.count):
        if args.supported:
            point, yaw = supported_landing(np.random.default_rng(seed + 22771))
            yield seed, *point, math.degrees(yaw), ("nw", "ne", "se", "sw")[seed % 4]
            continue
        rng = np.random.default_rng(seed + 9000)
        phi = rng.uniform(-180, 180)
        point = rng.uniform(-args.extent, args.extent, 2)
        if args.cardinal:
            phi = (seed % 4) * 90
        yield seed, *point, phi, ("nw", "ne", "se", "sw")[seed // 4 % 4]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--count", type=int)
    parser.add_argument("--start", type=int, default=0)
    parser.add_argument("--camera", choices=["v2", "v3"], default="v2")
    parser.add_argument("--fallback-gap", type=float, default=Calibration().fallback_gap_m)
    parser.add_argument("--width", type=int, default=1280)
    parser.add_argument("--fps", type=int, default=10)
    parser.add_argument(
        "--position-bias",
        type=float,
        default=0,
        help="Magnitude of a fixed landing offset in metres",
    )
    parser.add_argument(
        "--heading-error", type=float, default=0, help="Maximum absolute heading error in degrees"
    )
    parser.add_argument("--noise", action="store_true")
    parser.add_argument(
        "--post-release",
        action="store_true",
        help="Level fixture with A already at the dock. Report overhang and check the rover "
        "footprint independently of aircraft support. Simulation only.",
    )
    parser.add_argument(
        "--render-tags",
        action="store_true",
        help="Run the detector on the projected print textures throughout both landings",
    )
    parser.add_argument(
        "--chain",
        action="store_true",
        help="Generate the waiting rover with a preceding solo delivery",
    )
    parser.add_argument(
        "--prior-supported",
        action="store_true",
        help="Sample the prior aircraft across the entire pad in a chained test",
    )
    parser.add_argument("--delay-ms", type=int, default=50)
    parser.add_argument("--waiting-inset", type=float, default=0.3048)
    parser.add_argument(
        "--lowering-margin",
        type=float,
        default=0.0,
        help="Total uncertainty at release in meters, applied to both landings before motion",
    )
    parser.add_argument("--extent", type=float, default=0.25)
    parser.add_argument(
        "--supported",
        action="store_true",
        help="Sample the full supported area at each random yaw instead of a fixed extent",
    )
    parser.add_argument("--cardinal", action="store_true")
    parser.add_argument(
        "--lab-sweep",
        action="store_true",
        help="Drive the same exchange placements as landing_check.py --sweep",
    )
    parser.add_argument(
        "--random-pad",
        choices=["full", "edge"],
        help="Replay the browser's full-pad or exact-edge sweep, including overhangs, with B northwest",
    )
    parser.add_argument(
        "--near",
        type=float,
        nargs=3,
        action="append",
        metavar=("EAST_FT", "NORTH_FT", "DOCK_DEG"),
        help="Test a planner pose and all combinations of ±0.05 ft and ±2°. Repeat for more poses.",
    )
    parser.add_argument(
        "--corner", choices=["ne", "nw", "se", "sw"], help="Waiting corner for --near (default nw)"
    )
    parser.add_argument(
        "--flight-metrics", type=Path, help="Use data/aircraft.csv or a SITL flight-metrics JSON"
    )
    for name in ("plant", "pilot"):
        parser.add_argument(
            f"--{name}-geometry",
            type=float,
            nargs=4,
            metavar=("RADIUS_M", "TRACK_M", "AXLE_AHEAD_M", "TICKS_PER_TURN"),
            default=Calibration().geometry,
            help="Actual drivetrain" if name == "plant" else "Calibration on both rovers",
        )
    args = parser.parse_args()
    if args.random_pad and (
        args.near
        or args.lab_sweep
        or args.supported
        or args.flight_metrics
        or args.cardinal
        or args.chain
    ):
        parser.error("--random-pad sets the aircraft poses and waiting corner")
    if args.near:
        if (
            args.start
            or args.count is not None
            or args.lab_sweep
            or args.supported
            or args.flight_metrics
            or args.cardinal
            or args.chain
        ):
            parser.error("--near sets the poses and number of cases")
        if any(not math.isfinite(value) for pose in args.near for value in pose):
            parser.error("Use finite coordinates and heading for --near")
        args.corner = args.corner or "nw"
        args.count = 27 * len(args.near)
    elif args.corner:
        parser.error("--corner requires --near")
    elif args.count is None:
        args.count = 32
    if args.lab_sweep and (args.supported or args.flight_metrics or args.cardinal or args.chain):
        parser.error("--lab-sweep fixes the aircraft pose and waiting corner for each seed")
    if args.supported and (args.flight_metrics or args.cardinal):
        parser.error("--supported uses random headings and its own landing distribution")
    for radius, track, axle, ticks in (args.plant_geometry, args.pilot_geometry):
        if not (0 < radius < 0.1 and 0 < track < 0.5 and 0 <= axle < 0.1 and 1 <= ticks < 1e6):
            parser.error("Check geometry against the pilot's model limits")
    if args.prior_supported and not args.chain:
        parser.error("--prior-supported needs --chain")
    if args.chain and args.waiting_inset != 0.3048:
        parser.error("The first pilot chooses its own position for a chain")
    if not 0 <= args.lowering_margin < 1:
        parser.error("Check the lowering margin in meters")
    if not 0 <= args.position_bias <= 0.25 or not 0 <= args.heading_error <= 30:
        parser.error("Check aircraft RTK and heading errors")
    if (
        not 0 < args.fps <= 30
        or not 0 <= args.extent <= 1.2192
        or not 0 <= args.delay_ms <= 150
        or not 0.10 <= args.waiting_inset < SIDE_M / 2
        or args.start < 0
        or args.count <= 0
    ):
        parser.error("Invalid camera rate, landing extent, delay, start or count")
    args.out.mkdir(parents=True, exist_ok=False)
    outcomes = Counter()
    if args.render_tags:
        cv2.setNumThreads(1)
    lens = (PrintCamera if args.render_tags else Lens)(args.camera, args.width)
    pad = example_survey()
    with TemporaryDirectory() as temp, (args.out / "cases.csv").open("w", newline="") as f:
        folder = Path(temp)
        lib = build_drive(folder)
        writer = None
        for item in cases(args):
            result = trial(lib, folder, pad, lens, item, args)
            if writer is None:
                writer = csv.DictWriter(f, fieldnames=result)
                writer.writeheader()
            writer.writerow(result)
            f.flush()
            outcomes[result["stage"] + " - " + result["result"]] += 1
    report = json.dumps(dict(settings=vars(args), results=outcomes), indent=2, default=str)
    print(report)
    (args.out / "result.json").write_text(report + "\n")
    if not outcomes or any("unsafe" in key or "false completion" in key for key in outcomes):
        raise SystemExit(1)


if __name__ == "__main__":
    main()
