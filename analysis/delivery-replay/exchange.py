"""Two stationary-landed-aircraft rover missions, in one paused Gazebo world."""

import argparse
import base64
import csv
import json
import math
from pathlib import Path
from tempfile import TemporaryDirectory

import cv2
import numpy as np
from autopark import (
    PACKAGE,
    RELEASE,
    STOP,
    Detector,
    FrontCamera,
    build_drive,
    example_survey,
    geodetic,
    landing_pose,
    load_tag_map,
    measure,
    planar_rotation,
    prepare,
    server,
    telemetry,
)

# isort: split
from payload.dlz import ROVER_RADIUS, Survey, airframe_gap
from payload.interlock import confirm_peer
from payload.pilot import Calibration


def fixture(survey, xy, heading):
    """Known test fixture for the previous mission, not live localization."""
    coords = geodetic(survey.origin, xy)
    return dict(
        simulation_only=True,
        payload_id=1,
        source="aircraft_rtk_and_delivery_tags",
        latitude_deg=coords[0],
        longitude_deg=coords[1],
        parked_heading_enu_rad=heading,
        parked_enu_m=list(xy),
        dlz_corners_deg=survey.wgs84.tolist(),
        tag_ids=[20, 21],
    )


def run_leg(args, sim, pilot, survey, center, yaw, detector, camera, frames):
    rotation = planar_rotation(yaw)
    old_phase = ""
    leg = "capture" if pilot.returning else "delivery"
    for i in range(1120):
        ticks, gyro, ns, now, rgb, tags, vision, why = measure(
            sim, detector, camera, pilot, args, i
        )
        if i == 0:
            sim.command(STOP, 1)
            continue
        aircraft = telemetry(survey, center, yaw, ns)
        targets = pilot.step(now, ticks, gyro, aircraft, vision, (sim.ns - ns) / 1e9)
        pwm = sim.command(targets, i + 1)

        # Only the recorder and scorer see Gazebo model poses.
        _, x, y, heading = sim.truth[-1]
        local = rotation.T @ (np.array([x, y]) - center)
        est = pilot.landing.enu(pilot.xy)
        error = math.dist(est, [x, y]) * 1000
        angle = math.remainder(heading - yaw, math.tau)
        frame = dict(
            sim_ns=ns,
            time_s=now,
            leg=leg,
            phase=pilot.phase,
            tags=" ".join(str(t.id) for t in tags),
            payload_id=pilot.delivery.payload_id,
            target_distance_m=math.dist(local, pilot.target),
            dock_heading_error_rad=math.remainder(angle - pilot.dock[2], math.tau),
            measured_left_rad_s=sim.measured[0],
            measured_right_rad_s=sim.measured[1],
            used_tags=" ".join(map(str, vision[3])) if pilot.fix else "",
            rejection=pilot.reason or pilot.rejection or why,
            valid=bool(pilot.fix),
            dlz_x_m=x,
            dlz_y_m=y,
            yaw_rad=heading,
            estimated_dlz_x_m=est[0],
            estimated_dlz_y_m=est[1],
            fused_error_mm=error,
            plane_gap_m=airframe_gap(local),
            edge_gap_m=survey.edge_gap([x, y]),
            left_rad_s=targets[0],
            right_rad_s=targets[1],
            left_pwm=pwm[0],
            right_pwm=pwm[1],
            gyro_rad_s=gyro,
            left_ticks=int(ticks[0]),
            right_ticks=int(ticks[1]),
        )
        if args.export:
            frame["boxes"] = {str(t.id): [[p.x, p.y] for p in t.corners] for t in tags}
            ok, png = cv2.imencode(".png", rgb[:, :, ::-1], [cv2.IMWRITE_PNG_COMPRESSION, 3])
            if not ok:
                raise RuntimeError("Camera frame encoding failed")
            frame["png"] = base64.b64encode(png).decode()
        frames.append(frame)
        if pilot.phase != old_phase or i % 25 == 0:
            print(
                f"{now:5.1f} {leg} {pilot.phase} true {local.round(3)} yaw {angle:.2f} estimate {pilot.xy.round(3)} {pilot.yaw:.2f} cmd {np.round(targets, 2)} tags {frame['tags']} {frame['rejection']}",
                flush=True,
            )
            old_phase = pilot.phase
        if pilot.phase == "hold":
            raise ValueError(pilot.reason)
        if pilot.ready:
            sim.command(STOP, 0)
            if pilot.returning:
                err = np.r_[local - pilot.dock[:2], math.remainder(angle - pilot.dock[2], math.tau)]
                if (np.abs(err) > pilot.calibration.dock_tolerance).any():
                    raise RuntimeError(f"False alignment outside handoff tolerance {err}")
                print("ALIGNED error [m, m, rad]", err, flush=True)
            elif airframe_gap(local) < pilot.park_gap_m or math.dist(local, pilot.target) > 0.075:
                raise RuntimeError("Simulated delivery stop outside parking constraints")
            return now
    raise RuntimeError("Pilot failed to stop within its time budget")


def score(rover, waiting, survey, center, yaw, *, blocked_waiter=False, close_pass=False):
    """Check both disks throughout the run, including turns and parked periods."""
    rot = planar_rotation(yaw)
    paths = []
    stats = {}
    for name, vehicle in (("delivery", rover), ("capture", waiting)):
        if vehicle is None:
            continue
        poses = np.asarray(vehicle.truth)
        xy = poses[:, 1:3]
        frame = (xy - center) @ rot
        frame_gaps = (
            np.linalg.norm(np.maximum(abs(frame) - [0.145, 0.425], 0), axis=1) - ROVER_RADIUS
        )
        edge_gaps = (
            np.min(np.sum((xy[:, None, :] - survey.corners) * survey.normals, axis=2), axis=1)
            - ROVER_RADIUS
        )
        if name == "capture" and blocked_waiter and frame_gaps[0] <= 0:
            # Score A independently when B was already under the wing.
            # Keep B in all paired distances and report the actual overlap.
            # A blocked exchange stays failed. Log any settling or displacement
            # caused by the landing itself. B received no drive commands.
            stats["blocked_waiter_drift_m"] = float(np.linalg.norm(xy - xy[0], axis=1).max())
            stats["blocked_waiter_initial_gap_m"] = float(frame_gaps[0])
            if edge_gaps.min() < 0:
                raise RuntimeError("Blocked waiting rover left the pad")
        elif frame_gaps.min() <= 0 or edge_gaps.min() < 0:
            raise RuntimeError(f"{name} crossed a clearance envelope")
        stats[name + "_min_airframe_m"] = float(frame_gaps.min())
        stats[name + "_min_edge_m"] = float(edge_gaps.min())
        paths.append(poses)
    if len(paths) == 1:
        return stats
    _, a, b = np.intersect1d(paths[0][:, 0], paths[1][:, 0], return_indices=True)
    if len(a) < 2:
        raise RuntimeError("No paired ground truth for peer scoring")
    clearance = np.linalg.norm(paths[0][a, 1:3] - paths[1][b, 1:3], axis=1) - 2 * ROVER_RADIUS
    # Report the normal buffer even for a deliberately narrower pass.
    # A run cannot claim a wide pass after spending the buffer.
    stats["required_peer_gap_m"] = 0.006 if close_pass else 0.07
    if clearance.min() < stats["required_peer_gap_m"]:
        raise RuntimeError("Rover separation violated")
    stats["min_peer_gap_m"] = float(clearance.min())
    return stats


def run(args, folder):
    survey = Survey(json.loads(args.survey.read_text())) if args.survey else example_survey()
    center, yaw = landing_pose(survey, args.seed, None, args.pose)
    rot = planar_rotation(yaw)
    if args.parked:
        record = json.loads(args.parked.read_text())
    elif args.waiting:
        point = np.array(args.waiting[:2])
        record = fixture(survey, point, math.radians(args.waiting[2]))
    else:
        # Rotate the corner fixture with the measured polygon. Preserve the
        # original fixture exactly when using the example square.
        corner = survey.corners[np.argmax(survey.corners[:, 1] - survey.corners[:, 0])]
        point = corner * 0.75 if args.survey else np.array([-0.9144, 0.9144])
        record = fixture(survey, point, math.atan2(-point[1], -point[0]))
    library = build_drive(folder)
    calibration = Calibration(vision_range_m=args.range_m, capture_range_m=args.capture_range_m)

    def plan(rover, peer, parked=None):
        return prepare(
            library,
            survey,
            center,
            yaw,
            payload_id=rover,
            peer=peer,
            parked=parked,
            calibration=calibration,
        )

    delivery = plan(args.new_id, record)
    print("TARGET", delivery.landing.enu(delivery.target), "landing", center, yaw, flush=True)
    old_xy = survey.capture_position(record) + np.array(args.offset[:2])
    old_yaw = record["parked_heading_enu_rad"] + math.radians(args.offset[2])
    detector = Detector(families="tag36h11", quad_decimate=1.0)
    camera = FrontCamera(
        load_tag_map(PACKAGE / "config/aircraft_apriltag_map.yaml"), [0.058, 0, 0.05]
    )
    frames = []
    released = np.array(RELEASE[:2]) + args.release_offset[:2]
    xy = center + rot @ released
    true_heading = yaw + RELEASE[2] + math.radians(args.release_offset[2])
    # Reject invalid test fixtures separately from the pilot's preflight
    # decision. The pilot never sees these injected position errors.
    if (
        min(survey.edge_gap(xy), survey.edge_gap(old_xy)) < 0
        or min(airframe_gap(released), airframe_gap(rot.T @ (old_xy - center))) <= 0
        or math.dist(xy, old_xy) < 2 * ROVER_RADIUS + 0.07
    ):
        raise ValueError("Injected starting positions violate simulation clearances")
    with server(
        folder,
        survey,
        center,
        xy,
        yaw,
        library,
        rover_yaw=true_heading,
        peer_pose=(old_xy, old_yaw),
    ) as sim:
        now = run_leg(args, sim, delivery, survey, center, yaw, detector, camera, frames)
        new_record = json.loads(delivery.save(now, folder).read_text())
        returning = plan(record["payload_id"], new_record, record)
        confirm_peer(new_record, returning, telemetry(survey, center, yaw, sim.ns), after_us=1)
        print("CAPTURE route", returning.route, flush=True)
        sim.peer.ns = sim.ns
        run_leg(args, sim.peer, returning, survey, center, yaw, detector, camera, frames)
        stats = score(sim, sim.peer, survey, center, yaw)
    stop = next(f for f in frames if f["leg"] == "delivery" and f["phase"] == "ready")
    stats.update(
        park_time_s=stop["time_s"] - frames[0]["time_s"],
        capture_time_s=frames[-1]["time_s"] - stop["time_s"],
        dock_error_mm=frames[-1]["target_distance_m"] * 1000,
        dock_yaw_error_deg=math.degrees(frames[-1]["dock_heading_error_rad"]),
        parking_error_mm=stop["target_distance_m"] * 1000,
        parking_fix_error_mm=math.dist(
            survey.capture_position(new_record), [stop["dlz_x_m"], stop["dlz_y_m"]]
        )
        * 1000,
    )
    print("EXCHANGE", stats, flush=True)
    if args.export:
        stats.update(
            aircraft=center.tolist(),
            yaw=yaw,
            corners=survey.corners.tolist(),
            waiting=old_xy.tolist(),
            waiting_yaw=old_yaw,
            delivery_id=args.new_id,
            capture_id=record["payload_id"],
            target=delivery.landing.enu(delivery.target).tolist(),
            dock=returning.landing.enu(returning.target).tolist(),
            route=[returning.landing.enu(p).tolist() for p in returning.route],
        )
        export(args.export, frames, stats, new_record)


def export(out, frames, stats, record):
    from export import mcap
    from parking import overview

    out.mkdir(parents=True, exist_ok=False)
    for name, data in [("parked", record), ("summary", stats)]:
        (out / (name + ".json")).write_text(json.dumps(data, indent=2, allow_nan=False) + "\n")
    with (out / "samples.csv").open("w", newline="") as stream:
        w = csv.DictWriter(
            stream, [k for k in frames[0] if k not in ("boxes", "png")], extrasaction="ignore"
        )
        w.writeheader()
        w.writerows(frames)
    for i, f in enumerate(frames):
        f["overview"] = base64.b64encode(overview(frames, i, stats)).decode()
    mcap(out / "exchange.mcap", frames, exchange=True)
    print("Verified", out / "exchange.mcap")
    previews = []
    for f in frames:
        jpeg = cv2.imdecode(np.frombuffer(base64.b64decode(f["png"]), np.uint8), cv2.IMREAD_COLOR)
        ok, jpg = cv2.imencode(
            ".jpg",
            cv2.resize(
                jpeg,
                (800, round(800 * jpeg.shape[0] / jpeg.shape[1])),
                interpolation=cv2.INTER_AREA,
            ),
            [cv2.IMWRITE_JPEG_QUALITY, 87],
        )
        if not ok:
            raise RuntimeError("Failed to encode replay preview")
        sample = {k: v for k, v in f.items() if k not in ("png", "overview")}
        previews.append(dict(sample, jpg=base64.b64encode(jpg).decode()))
    data = json.dumps(dict(stats=stats, frames=previews), separators=(",", ":"), allow_nan=False)
    template = Path(__file__).with_name("exchange.html").read_text(encoding="utf8")
    (out / "exchange.html").write_text(
        template.replace("/*REPLAY*/null", data.replace("<", r"\u003c")), encoding="utf8"
    )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    location = parser.add_mutually_exclusive_group()
    location.add_argument("--pose", type=float, nargs=3, metavar=("E", "N", "YAW_DEG"))
    location.add_argument("--seed", type=int)
    parser.add_argument("--survey", type=Path)
    original = parser.add_mutually_exclusive_group()
    original.add_argument(
        "--waiting",
        type=float,
        nargs=3,
        metavar=("E", "N", "YAW_DEG"),
    )
    original.add_argument("--parked", type=Path, help="Simulation-only prior parking record")
    parser.add_argument("--new-id", type=int, default=0)
    parser.add_argument("--range-m", type=float, default=Calibration().vision_range_m)
    parser.add_argument("--capture-range-m", type=float, default=Calibration().capture_range_m)
    parser.add_argument(
        "--offset", type=float, nargs=3, default=[0, 0, 0], metavar=("E", "N", "YAW_DEG")
    )
    parser.add_argument(
        "--release-offset",
        type=float,
        nargs=3,
        default=[0, 0.018, 0],
        metavar=("X", "Y", "YAW_DEG"),
        help="Actual ground release error in aircraft axes. Hidden from the pilot.",
    )
    parser.add_argument("--vision-stride", type=int, choices=(1, 2), default=2)
    parser.add_argument("--drop", type=float, nargs=2, metavar=("START_S", "END_S"))
    parser.add_argument("--drop-leg", choices=("capture", "delivery"), default="capture")
    parser.add_argument("--export", type=Path)
    args = parser.parse_args()
    if not np.isfinite(
        [
            *args.offset,
            *args.release_offset,
            *(args.pose or ()),
            *(args.waiting or ()),
            *(args.drop or ()),
        ]
    ).all():
        parser.error("Coordinates and time windows must be finite")
    if args.drop and not 0 <= args.drop[0] < args.drop[1]:
        parser.error("Drop window must have positive duration")
    if args.export and args.export.exists():
        parser.error("Select a new export folder")
    if args.pose is None and args.seed is None:
        args.pose = [0.0, 0.0, 0.0]
    with TemporaryDirectory() as directory:
        try:
            run(args, Path(directory))
        except ValueError as exc:
            print("HOLD", exc)
            raise SystemExit(2) from exc


if __name__ == "__main__":
    main()
