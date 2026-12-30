"""Closed-loop Gazebo delivery with surveyed corners, wheel feedback, IMU and vision."""

import argparse
import base64
import csv
import json
import math
from collections import Counter
from pathlib import Path
from tempfile import TemporaryDirectory

import cv2
import numpy as np
from gazebo import build_drive, server, stamp
from geographiclib.geodesic import Geodesic
from replay import PACKAGE, Aircraft, Delivery, FrontCamera, load_tag_map, summary

# replay locates the local ROS sources without requiring a colcon install.
# isort: split
from payload.capture import capture_pose
from payload.dlz import (
    EDGE_RESERVE,
    SIDE_M,
    SPAR_OFFSET,
    Survey,
    airframe_gap,
    planar_rotation,
)
from payload.pilot import Calibration, Parking
from payload.tag_detector import Detector
from payload.tag_image import detect

GOAL_TOLERANCE = 0.075
STOP = (0, 0)

# Synthetic antenna lever, upright PX4 attitude and release calibration for the fixture only.
S = math.sqrt(0.5)
RELEASE = (-0.28, 0.0, 0.0)


def geodetic(origin, enu):
    east, north = enu
    fix = Geodesic.WGS84.Direct(*origin, math.degrees(math.atan2(east, north)), math.hypot(*enu))
    return fix["lat2"], fix["lon2"]


def example_survey():
    corners = np.array([[-1, -1], [1, -1], [1, 1], [-1, 1]]) * (SIDE_M / 2)
    return Survey([geodetic((47.3979710577, 8.5461637398), p) for p in corners])


def telemetry(survey, center, yaw, ns):
    # Rotate the complete nose-up FRD-to-NED attitude about NED down by -yaw.
    c, s = math.cos(yaw / 2) / 2, math.sin(yaw / 2) / 2
    q = (c + s, -c + s, c + s, c - s)
    antenna = center + planar_rotation(yaw) @ (SPAR_OFFSET + [0.05, 0.10])
    return Aircraft(*geodetic(survey.origin, antenna), 6, ns // 1000, ns // 1000, q)


def landing_pose(survey, seed, edge, pose, inward=False):
    if pose:
        return np.array(pose[:2]), math.radians(pose[2])
    rng = np.random.default_rng(seed)
    yaw = rng.uniform(-math.pi, math.pi)
    # Uniform centers up to the surveyed boundary. No retry on an infeasible landing.
    a, b = rng.random(2)
    if edge is not None:
        a, b = [(a, 0), (1, b), (a, 1), (0, b)][edge]
    c = survey.corners
    center = (1 - b) * ((1 - a) * c[0] + a * c[1]) + b * ((1 - a) * c[3] + a * c[2])
    # Dock is on -X. This is a comparison of aircraft headings, never a correction
    # applied to an actual landing or to the rover's view of the aircraft.
    if inward:
        yaw = math.atan2(center[1], center[0])
    return center, yaw


def prepare(
    library, survey, center, yaw, *, payload_id=0, peer=None, parked=None, calibration=Calibration()
):
    delivery = Delivery(payload_id, [-0.30, 0.10, -0.05], [S, 0, S, 0])
    return Parking(
        library,
        survey,
        delivery,
        telemetry(survey, center, yaw, 1_000_000),
        RELEASE,
        peer=peer,
        parked=parked,
        simulation=True,
        calibration=calibration,
    )


def sweep(survey, count, folder):
    """Compare the same landing centers without starting Gazebo or commanding motion."""
    library = build_drive(folder)
    for inward in (False, True):
        outcomes = Counter()
        for seed in range(count):
            center, yaw = landing_pose(survey, seed, None, None, inward)
            try:
                pilot = prepare(library, survey, center, yaw)
            except ValueError as exc:
                outcomes[str(exc)] += 1
                continue
            assert pilot.landing.edge_gap(pilot.target) >= EDGE_RESERVE
            assert airframe_gap(pilot.target) >= pilot.park_gap_m
            outcomes["plan available"] += 1
        print("Dock inward" if inward else "Random yaw", dict(outcomes))


def decode_image(image, info, detector, camera, pilot, *, process=True):
    ns = stamp(image)
    rgb = np.frombuffer(image.data, np.uint8).reshape(image.height, image.width, 3)
    tags, vision, rejection = decode_rgb(
        rgb, ns, info.intrinsics.k, info.distortion.k, detector, camera, pilot, process=process
    )
    return rgb, tags, vision, rejection


def decode_rgb(rgb, ns, k, distortion, detector, camera, pilot, *, process=True, crop=True):
    tags = (
        list(
            detect(
                detector,
                rgb,
                k if crop else None,
                pitch_rad=camera.pitch_rad,
                roll_rad=camera.roll_rad,
            )
        )
        if process
        else []
    )
    vision = None
    rejection = ""
    try:
        if pilot.returning or pilot.tracker:
            pose = capture_pose(
                camera, tags, k, distortion, pilot.xy, pilot.yaw, delivery=bool(pilot.tracker)
            )
        else:
            pose = camera.pose(tags, k, distortion)
        vision = (ns, *pose)
    except (ValueError, cv2.error, np.linalg.LinAlgError) as exc:
        rejection = str(exc)
    if not process:
        rejection = "Between camera updates"
    return tags, vision, rejection


def measure(sim, detector, camera, pilot, args, i):
    ticks, gyro, image, info = sim.read(pilot.calibration.geometry[3])
    ns, now = stamp(image), sim.ns / 1e9
    rgb, tags, vision, rejection = decode_image(
        image, info, detector, camera, pilot, process=i % args.vision_stride == 0
    )
    leg = "capture" if pilot.returning else "delivery"
    if (
        args.drop
        and getattr(args, "drop_leg", leg) == leg
        and args.drop[0] <= (i - 1) / 10 < args.drop[1]
    ):
        vision = None
        rejection = "Injected camera outage"
    return ticks, gyro, ns, now, rgb, tags, vision, rejection


def run(args, survey, center, yaw, folder):
    rotation = planar_rotation(yaw)
    library = build_drive(folder)
    try:
        pilot = prepare(library, survey, center, yaw)
    except ValueError as exc:
        print("HOLD before release:", exc)
        return False
    print("Target ENU", pilot.landing.enu(pilot.target), "aircraft frame", pilot.target, flush=True)
    camera = FrontCamera(
        load_tag_map(PACKAGE / "config/aircraft_apriltag_map.yaml"), [0.058, 0, 0.05]
    )
    detector = Detector(families="tag36h11", quad_decimate=1.0)
    # Offset from nominal release. The controller sees only the calibration above.
    xy = center + rotation @ [-0.28, 0.018]
    frames = []
    with server(folder, survey, center, xy, yaw, library) as sim:
        for i in range(360):
            ticks, gyro, ns, now, rgb, tags, vision, rejection = measure(
                sim, detector, camera, pilot, args, i
            )
            aircraft = telemetry(survey, center, yaw, ns)
            if i == 0:
                sim.command(STOP, 1)
                continue
            targets = pilot.step(now, ticks, gyro, aircraft, vision, (sim.ns - ns) / 1e9)
            pwm = sim.command(targets, i + 1)
            if pilot.phase == "hold":
                print("HOLD", pilot.reason)
                return False

            # Truth enters only after the command. No pose feedback into the pilot.
            _, east, north, heading = sim.truth[-1]
            local = rotation.T @ (np.array([east, north]) - center)
            spar = local - SPAR_OFFSET
            fix = pilot.fix
            estimate = pilot.landing.enu(pilot.xy)
            ref = geodetic(survey.origin, [east, north])
            err = None
            if fix:
                err = (
                    Geodesic.WGS84.Inverse(*ref, fix["latitude_deg"], fix["longitude_deg"])["s12"]
                    * 1000
                )
            if i % 10 == 0 or pilot.ready or (pilot.phase == "settle" and not fix and tags):
                print(
                    f"{now:5.1f}s {pilot.phase} xy={local.round(3)} yaw={heading - yaw:.2f} "
                    f"est={pilot.xy.round(3)} cmd={np.round(targets, 2)} "
                    f"pwm={np.round(pwm, 2)} tags={[t.id for t in tags]} {pilot.rejection or rejection}",
                    flush=True,
                )
            frame = dict(
                sim_ns=ns,
                time_s=(i - 1) / 10,
                phase=pilot.phase,
                tags=" ".join(str(t.id) for t in tags),
                used_tags=" ".join(map(str, vision[3])) if fix else "",
                valid=bool(fix),
                rejection=pilot.rejection or rejection,
                truth_x_m=spar[0],
                truth_y_m=spar[1],
                dlz_x_m=east,
                dlz_y_m=north,
                yaw_rad=heading,
                plane_gap_m=airframe_gap(local),
                edge_gap_m=survey.edge_gap([east, north]),
                estimated_dlz_x_m=estimate[0],
                estimated_dlz_y_m=estimate[1],
                estimate_x_m=pilot.xy[0] - SPAR_OFFSET[0],
                estimate_y_m=pilot.xy[1] - SPAR_OFFSET[1],
                latitude_deg=fix["latitude_deg"] if fix else None,
                longitude_deg=fix["longitude_deg"] if fix else None,
                error_mm=err,
                fused_error_mm=1000 * math.dist(estimate, [east, north]),
                left_rad_s=targets[0],
                right_rad_s=targets[1],
                gyro_rad_s=gyro,
                left_ticks=ticks[0],
                right_ticks=ticks[1],
                left_pwm=pwm[0],
                right_pwm=pwm[1],
                measured_left_rad_s=sim.measured[0],
                measured_right_rad_s=sim.measured[1],
                saved=pilot.ready,
            )
            if args.export:
                frame["boxes"] = {str(t.id): [[p.x, p.y] for p in t.corners] for t in tags}
                ok, png = cv2.imencode(".png", rgb[:, :, ::-1], [cv2.IMWRITE_PNG_COMPRESSION, 3])
                if not ok:
                    raise ValueError("Failed to encode camera")
                frame["png"] = base64.b64encode(png).decode()
            frames.append(frame)
            if pilot.ready:
                break
        record = json.loads(pilot.save(now, folder, simulation=True).read_text())
        truth = np.array(sim.truth)
    # Check the entire route, including the blind reverse.
    poses = truth[:, 1:3]
    points = (poses - center) @ rotation
    if min(map(airframe_gap, points)) <= 0 or min(map(survey.edge_gap, poses)) < EDGE_RESERVE:
        raise ValueError("Simulated rover crossed an envelope")
    if (
        airframe_gap(points[-1]) < pilot.park_gap_m
        or math.dist(points[-1], pilot.target) > GOAL_TOLERANCE
    ):
        raise ValueError("Simulated stop outside parking constraints")
    stats = summary(frames)
    trail = np.array([[f["dlz_x_m"], f["dlz_y_m"]] for f in frames])
    stats.update(
        peak_speed_m_s=float(np.linalg.norm(np.diff(trail, axis=0), axis=1).max() * 10),
        peak_turn_rad_s=max(abs(f["gyro_rad_s"]) for f in frames),
        peak_wheel_rad_s=max(
            max(abs(f["measured_left_rad_s"]), abs(f["measured_right_rad_s"])) for f in frames
        ),
        stop_drift_m=math.dist(
            trail[-1],
            trail[1 + max(j for j, f in enumerate(frames) if f["left_rad_s"] or f["right_rad_s"])],
        ),
        aircraft=center.tolist(),
        yaw=yaw,
        corners=survey.corners.tolist(),
        target=pilot.landing.enu(pilot.target).tolist(),
    )
    print("PARKED", stats, flush=True)
    if args.export:
        export(args.export, frames, stats, record)
    return True


def export(out, frames, stats, record):
    from export import mcap, write_player
    from parking import overview

    out.mkdir(exist_ok=True, parents=True)
    (out / "parked.json").write_text(json.dumps(record, indent=2) + "\n")
    with (out / "samples.csv").open("w", newline="") as stream:
        writer = csv.DictWriter(
            stream, [k for k in frames[0] if k not in ("boxes", "png")], extrasaction="ignore"
        )
        writer.writeheader()
        writer.writerows(frames)
    for i, frame in enumerate(frames):
        frame["overview"] = base64.b64encode(overview(frames, i, stats)).decode()
    mcap(out / "delivery.mcap", frames)
    write_player(out, frames, stats)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--survey", type=Path, help="JSON of four [lat,lon] pairs in perimeter order"
    )
    parser.add_argument("--seed", type=int, help="Repeat a landing, otherwise draw a new one")
    parser.add_argument(
        "--inward",
        action="store_true",
        help="Point the dock toward survey center for sampled landings",
    )
    parser.add_argument(
        "--sweep", type=int, help="Compare preflight geometry only over N seeds starting at zero"
    )
    group = parser.add_mutually_exclusive_group()
    group.add_argument(
        "--edge", type=int, choices=range(4), help="Put aircraft center on this edge"
    )
    group.add_argument("--pose", type=float, nargs=3, metavar=("EAST", "NORTH", "YAW_DEG"))
    parser.add_argument("--drop", type=float, nargs=2, metavar=("START_S", "END_S"))
    parser.add_argument(
        "--vision-stride", type=int, choices=[1, 2], default=1, help="1 for 10 Hz, 2 for 5 Hz"
    )
    parser.add_argument(
        "--export", type=Path, help="New directory for HTML, MCAP, CSV and simulated fix"
    )
    args = parser.parse_args()
    if args.export and args.export.exists():
        parser.error("Choose a new export folder to avoid confusing an old fix with this run")
    survey = Survey(json.loads(args.survey.read_text())) if args.survey else example_survey()
    if args.sweep is not None:
        if args.sweep < 1 or args.pose or args.inward or args.edge is not None or args.export:
            parser.error("Use --sweep with a positive count and optional survey only")
        with TemporaryDirectory() as name:
            sweep(survey, args.sweep, Path(name))
        return
    if args.pose and args.inward:
        parser.error("An explicit pose already specifies yaw")
    center, yaw = landing_pose(survey, args.seed, args.edge, args.pose, args.inward)
    print("Landing ENU", center, "yaw deg", math.degrees(yaw), flush=True)
    with TemporaryDirectory() as name:
        if not run(args, survey, center, yaw, Path(name)):
            raise SystemExit(2)


if __name__ == "__main__":
    main()
