"""Sensor-level stress tests for the two-rover exchange on a horizontal landing pad."""

import argparse
import csv
import json
import math
from collections import Counter, deque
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
from payload.dlz import EDGE_RESERVE, PARK_GAP, SIDE_M, SPAR_OFFSET, airframe_gap, direction
from payload.permission import inside_pad
from payload.tag_image import band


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
            if (pixels < [3, self.start + 3]).any() or (
                pixels > [self.width - 3, self.end - 3]
            ).any():
                continue
            if np.linalg.norm(pixels - np.roll(pixels, 1, axis=0), axis=1).min() < 12:
                continue
            if noisy:
                if rng.random() < 0.035:
                    continue
                pixels += rng.normal(0, 0.30, pixels.shape)
            detections.append(
                SimpleNamespace(
                    id=tag,
                    family=camera.family,
                    hamming=0,
                    decision_margin=60.0,
                    corners=[SimpleNamespace(x=x, y=y) for x, y in pixels],
                )
            )
        return detections


def difference(angle):
    return math.remainder(angle, math.tau)


def motion(pilot, lens, xy, heading, center, yaw, actual_peer, rng, args, truth):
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
    guard = math.inf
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
                        delivery=not pilot.returning,
                    ),
                )
            except (ValueError, cv2.error, np.linalg.LinAlgError):
                missed += 1
        reported = telemetry(pilot.landing.survey, center, yaw, round(now * 1e9))
        speed[:] = pilot.step(now, np.rint(ticks), gyro + bias, reported, pose, age)
        guard = min(
            guard,
            airframe_gap(xy),
            pilot.landing.survey.edge_gap(truth(xy)) - EDGE_RESERVE,
            math.dist(xy, actual_peer) - 0.27 if actual_peer is not None else math.inf,
        )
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


def first_delivery(lib, folder, pad, lens, args, seed, stats):
    """Run the prior flight's ground leg. Only the saved record reaches the next pilot."""
    stats["stage"] = "prior"
    rng = np.random.default_rng(seed + 40000)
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

    def truth(xy):
        return true_center + planar_rotation(true_yaw) @ xy

    release = pilot.dock.copy()
    if args.noise:
        release += rng.uniform([-0.008, -0.020, -0.05], [0.008, 0.020, 0.05])
    result, stop, angle, now, clearance, _ = motion(
        pilot, lens, release[:2], release[2], center, yaw, None, rng, args, truth
    )
    if result != "ready":
        raise ValueError(result)
    record = json.loads(pilot.save(now, folder, attempt_id=f"prior-{seed}").read_text())
    position = truth(stop)
    stats.update(
        prior_s=round(now - 10 + 0.1, 2),
        prior_mm=round(math.dist(position, pad.capture_position(record)) * 1000, 2),
        prior_margin_m=round(clearance, 4),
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
        camera=args.camera,
        stage="plan",
        result="",
        drive_s=0,
        return_s=0,
        park_mm=None,
        record_mm=None,
        dock_mm=None,
        heading_error_deg=None,
        margin_m=None,
        required_gap_m=None,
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
        inside_pad(delivery.landing, 0.035)
        returning = prepare(
            lib, pad, center, yaw, payload_id=1, parked=waiting, calibration=calibrated_pilot(args)
        )
        parked = rotation.T @ (target - true_center)
        heading = (
            difference(prior_yaw - true_yaw)
            if args.chain
            else difference(returning.yaw + yaw - true_yaw)
        )
        release = delivery.dock.copy()
        if args.noise:
            if not args.chain:
                parked += rng.uniform(-0.025, 0.025, 2)
                heading = difference(heading + rng.uniform(-0.08, 0.08))
            release += rng.uniform([-0.008, -0.020, -0.05], [0.008, 0.020, 0.05])
        else:
            release[1] += 0.018
        stats["stage"] = "delivery"
        stats["required_gap_m"] = delivery.park_gap_m
        why, stop, angle, now, guard, _ = motion(
            delivery, lens, release[:2], release[2], center, yaw, parked, rng, args, truth
        )
        stats.update(
            drive_s=round(now - 10 + 0.1, 2),
            margin_m=round(guard, 4),
            park_mm=round(math.dist(stop, delivery.target) * 1000, 2),
        )
        if why != "ready":
            stats["result"] = why
            return stats
        saved = json.loads(delivery.save(now, folder).read_text())
        stats["record_mm"] = round(math.dist(truth(stop), pad.capture_position(saved)) * 1000, 2)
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
        why, end, angle, now, guard, _ = motion(
            capture, lens, parked, heading, center, yaw, stop, rng, args, truth
        )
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


def cases(args):
    if args.flight_metrics:
        seen = set()
        for row in json.loads(args.flight_metrics.read_text()):
            p = row["flight"]
            if p.get("dock_deg") is None:
                continue
            number = int(p["id"].removeprefix("run-"))
            if number < 1 or number in seen:
                raise ValueError("Each landing needs a distinct positive run number")
            seen.add(number)
            for corner, where in enumerate(("nw", "ne", "se", "sw")):
                # Apply only the observed horizontal pose to a level plane. A rejected
                # contact is useful for this stress test but can never authorize motion.
                yield (
                    number * 10 + corner,
                    p["dx_east_m"],
                    p["dy_north_m"],
                    90 - p["upright_deg"],
                    where,
                )
        return
    for seed in range(args.start, args.start + args.count):
        rng = np.random.default_rng(seed + 9000)
        phi = rng.uniform(-180, 180)
        point = rng.uniform(-args.extent, args.extent, 2)
        if args.cardinal:
            phi = (seed % 4) * 90
        yield seed, *point, phi, ("nw", "ne", "se", "sw")[seed // 4 % 4]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--count", type=int, default=32)
    parser.add_argument("--start", type=int, default=0)
    parser.add_argument("--camera", choices=["v2", "v3"], default="v2")
    parser.add_argument("--fallback-gap", type=float, default=PARK_GAP)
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
        "--chain",
        action="store_true",
        help="Generate the waiting rover with a preceding solo delivery",
    )
    parser.add_argument("--delay-ms", type=int, default=50)
    parser.add_argument("--waiting-inset", type=float, default=0.3048)
    parser.add_argument("--extent", type=float, default=0.25)
    parser.add_argument("--cardinal", action="store_true")
    parser.add_argument("--flight-metrics", type=Path)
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
    for radius, track, axle, ticks in (args.plant_geometry, args.pilot_geometry):
        if not (0 < radius < 0.1 and 0 < track < 0.5 and 0 <= axle < 0.1 and 1 <= ticks < 1e6):
            parser.error("Check geometry against the pilot's model limits")
    if args.chain and args.waiting_inset != 0.3048:
        parser.error("The first pilot chooses its own position for a chain")
    if not 0 <= args.position_bias <= 0.25 or not 0 <= args.heading_error <= 30:
        parser.error("Check aircraft RTK and heading errors")
    if (
        not 0 < args.fps <= 30
        or not 0 <= args.extent <= 1.2192
        or not 0 <= args.delay_ms <= 150
        or not 0.22 <= args.waiting_inset < SIDE_M / 2
        or args.count <= 0
    ):
        parser.error("Invalid camera rate, landing extent, delay or count")
    args.out.mkdir(parents=True, exist_ok=False)
    outcomes = Counter()
    lens = Lens(args.camera, args.width)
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
