"""Run the rover pilot against a real, independently clocked Gazebo camera."""

import argparse
import csv
import json
import math
from collections import Counter
from contextlib import nullcontext
from pathlib import Path
from tempfile import TemporaryDirectory
from time import perf_counter_ns
from zipfile import ZipFile

import cv2
import numpy as np
from autopark import (
    PACKAGE,
    RELEASE,
    STOP,
    Calibration,
    Detector,
    FrontCamera,
    build_drive,
    decode_image,
    example_survey,
    load_tag_map,
    planar_rotation,
    prepare,
    server,
    stamp,
    telemetry,
)
from exchange import fixture, score
from mission import support_gap
from worker import Worker, costs_by_phase

# isort: split
from payload.dlz import airframe_gap
from payload.interlock import confirm_peer
from payload.permission import inside_pad

# Aircraft east, north, and mathematical yaw about up. The dock faces -X.
CASES = {
    "center": (0, 0, 0),
    "edge": (1.2192, 0, 0),
    "back": (0, 0, 180),
    "oblique": (0.96, 0.05, 63.6),
}


LENSES = {
    "legacy": (1.74, 960),
    "v2": (math.radians(62.2), 960),
    "v3": (math.radians(66), 720),
}


def summarize(rows, result, reason):
    exposures = [t for r in rows for t in r["shutter_ns"]]
    processed = [r for r in rows if r["used_ns"] is not None]
    ms = [r["decode_ms"] for r in processed]
    elapsed = (rows[-1]["tick_ns"] - rows[0]["tick_ns"] + 100_000_000) / 1e9
    if len(set(exposures)) != len(exposures):
        raise RuntimeError("Duplicate exposure timestamp")
    return dict(
        leg=rows[0]["leg"],
        result=result,
        reason=reason,
        phase=rows[-1]["phase"],
        elapsed_s=round(elapsed, 2),
        images=len(exposures),
        measured_fps=round((len(exposures) - 1) * 1e9 / (exposures[-1] - exposures[0]), 3)
        if len(exposures) > 1
        else None,
        processed=len(processed),
        overwritten=rows[-1]["overwritten"],
        service_p95_ms=round(float(np.percentile([r["service_ms"] for r in processed], 95)), 3)
        if processed
        else None,
        accepted=sum(r["accepted"] for r in rows),
        max_age_ms=max((r["age_ms"] for r in processed), default=None),
        host_decode_p50_ms=round(float(np.median(ms)), 2) if ms else None,
        host_decode_p95_ms=round(float(np.percentile(ms, 95)), 2) if ms else None,
        goal_error_mm=round(rows[-1]["error_mm"], 2),
        yaw_error_deg=round(rows[-1]["yaw_error_deg"], 3) if rows[0]["leg"] == "capture" else None,
        rejections=dict(Counter(r["why"] for r in processed if r["why"])),
    )


def run_leg(sim, pilot, pad, center, yaw, args, detector, camera, folder, trace, recording):
    rot = planar_rotation(yaw)
    leg = "capture" if pilot.returning else "delivery"
    rows = []
    photographed = set()
    sim.read(pilot.calibration.geometry[3])
    start_ticks = None
    sim.command(STOP, 1)
    last_seen = last_result = sim.ns
    costs = costs_by_phase(args.workload, leg) if args.workload else None
    worker = Worker(args.delay_ms, costs, args.mips)
    for i in range(1120):
        ticks, gyro, _, info = sim.read(pilot.calibration.geometry[3])
        if start_ticks is None:
            start_ticks = ticks
        ticks = np.rint(start_ticks + (ticks - start_ticks) * args.encoder_scale)
        gyro += args.gyro_bias
        now_ns = sim.ns
        now = now_ns / 1e9
        arrived = []
        for image in sorted(tuple(sim.images), key=stamp):
            ns = stamp(image)
            if last_seen < ns <= now_ns:
                arrived.append(ns)
                worker.submit(ns, image, pilot.phase)
                last_seen = ns
        result = worker.take(now_ns)
        age_ms = decode_ms = used_ns = service_ms = None
        why = ""
        tags = []
        vision = None
        if result is not None:
            used_ns, selected, service_ns = result
            service_ms = service_ns / 1e6
            age_ms = (now_ns - used_ns) / 1e6
            start = perf_counter_ns()
            rgb, tags, vision, why = decode_image(selected, info, detector, camera, pilot)
            decode_ms = (perf_counter_ns() - start) / 1e6
            last_result = now_ns
            if recording:
                valid, data = cv2.imencode(
                    ".png", rgb[:, :, ::-1], [cv2.IMWRITE_PNG_COMPRESSION, 1]
                )
                if not valid:
                    raise OSError("Could not encode recorded frame")
                recording.writestr(f"{leg}-{used_ns}.png", data.tobytes())
            if args.drop and args.drop_leg == leg and args.drop[0] <= i / 10 < args.drop[1]:
                vision, why = None, "Injected tag outage"
            if args.photos and pilot.phase not in photographed:
                photographed.add(pilot.phase)
                file = args.out / f"{leg}-{pilot.phase}-{used_ns}.png"
                if not cv2.imwrite(str(file), rgb[:, :, ::-1]):
                    raise OSError(f"Could not save {file}")
        plane = telemetry(pad, center, yaw, now_ns)
        stalled = now_ns - last_result > 500_000_000
        cmd = STOP if stalled else pilot.step(now, ticks, gyro, plane, vision, (age_ms or 0) / 1000)
        sim.command(cmd, 0 if stalled else i + 2)

        # Scoring observes the simulated pose only after motor targets have been computed.
        _, x, y, h = sim.truth[-1]
        point = rot.T @ (np.array([x, y]) - center)
        heading = math.remainder(h - yaw - pilot.dock[2], math.tau)
        if vision and not pilot.fix:
            why = pilot.rejection or "Pose rejected by pilot"
        row = dict(
            leg=leg,
            phase=pilot.phase,
            tick_ns=now_ns,
            left_ticks=int(ticks[0]),
            right_ticks=int(ticks[1]),
            gyro_rad_s=gyro,
            shutter_ns=arrived,
            used_ns=used_ns,
            age_ms=age_ms,
            decode_ms=decode_ms,
            service_ms=service_ms,
            overwritten=worker.dropped,
            tags=[int(t.id) for t in tags],
            why=why,
            accepted=bool(pilot.fix) and not stalled,
            error_mm=math.dist(point, pilot.target) * 1000,
            yaw_error_deg=math.degrees(heading),
            left_rad_s=cmd[0],
            right_rad_s=cmd[1],
            east_m=x,
            north_m=y,
            estimate_x=pilot.xy[0],
            estimate_y=pilot.xy[1],
            estimate_yaw=pilot.yaw,
        )
        rows.append(row)
        trace.append(row)
        if len(rows) == 1 or rows[-2]["phase"] != pilot.phase:
            print(f"{leg} {i / 10:5.1f} s  {pilot.phase}", flush=True)
        if stalled or pilot.phase == "hold":
            sim.command(STOP, 0)
            return summarize(
                rows, "hold", "Missing detector heartbeat" if stalled else pilot.reason
            ), None
        if pilot.ready:
            sim.command(STOP, 0)
            if pilot.returning:
                err = np.r_[point - pilot.dock[:2], heading]
                if (abs(err) > pilot.calibration.dock_tolerance).any():
                    raise RuntimeError(f"False capture completion {err}")
                return summarize(rows, "pass", ""), None
            if airframe_gap(point) < pilot.park_gap_m or math.dist(point, pilot.target) > 0.075:
                raise RuntimeError("False parking completion")
            try:
                parked = json.loads(pilot.save(now, folder).read_text())
            except ValueError as exc:
                return summarize(rows, "hold", str(exc)), None
            summary = summarize(rows, "pass", "")
            summary["saved_error_mm"] = round(
                math.dist(pad.capture_position(parked), [x, y]) * 1000, 2
            )
            return summary, parked
    raise RuntimeError("Controller missed its stop deadline")


def prior_delivery(folder, pad):
    """Return the actual saved record for planning. Only Gazebo gets the stop error."""
    record = json.loads((folder / "parked.json").read_text())
    result = json.loads((folder / "result.json").read_text())
    with (folder / "trace.csv").open(newline="") as stream:
        drive = [row for row in csv.DictReader(stream) if row["leg"] == "delivery"]
    if (
        record.get("simulation_only") is not True
        or result.get("camera_stress_only")
        or result["support_clearance_m"] < 0.035
        or not drive
        or drive[-1]["phase"] != "ready"
        or result["legs"][0]["result"] != "pass"
        or record["payload_id"] not in (0, 1)
        or record["payload_id"] != result.get("delivery_id", 0)
    ):
        raise ValueError("Expected a completed simulated delivery with its own record")
    position = pad.capture_position(record)
    actual = np.array([float(drive[-1][key]) for key in ("east_m", "north_m")])
    heading = result["landing_enu_deg"][2] + float(drive[-1]["yaw_error_deg"])
    yaw_error = math.remainder(heading - math.degrees(record["parked_heading_enu_rad"]), 360)
    if abs(math.dist(position, actual) * 1000 - result["legs"][0]["saved_error_mm"]) > 0.02:
        raise ValueError("Saved fix and prior drive trace disagree")
    return record, [*(actual - position), yaw_error]


def planning_hold(exc, leg="plan"):
    """Keep the delivery trace when the measured stop closes the capture route."""
    return dict(
        leg=leg,
        result="hold",
        phase="hold",
        reason=str(exc),
        elapsed_s=0,
        processed=0,
        overwritten=0,
        max_age_ms=None,
        service_p95_ms=None,
        accepted=0,
        goal_error_mm=None,
    )


def run(args, folder, recording):
    pad = example_survey()
    east, north, degrees = args.pose if args.pose is not None else CASES[args.case]
    camera_hfov, image_height = LENSES[args.camera]
    image_height = image_height * args.width // 1280
    camera_yaw = math.radians(args.camera_yaw_deg)
    center = np.array([east, north])
    yaw = math.radians(degrees)
    rot = planar_rotation(yaw)
    lib = build_drive(folder)
    initial = np.array([1 if "e" in args.corner else -1, 1 if "n" in args.corner else -1]) * 0.9144
    if args.waiting_enu is not None:
        initial = np.asarray(args.waiting_enu)
    initial_heading = math.atan2(-initial[1], -initial[0])
    waiting = fixture(pad, initial, initial_heading)
    if args.previous:
        waiting, previous_error = prior_delivery(args.previous, pad)
        initial = pad.capture_position(waiting)
        initial_heading = waiting["parked_heading_enu_rad"]
    old_id = waiting["payload_id"]
    new_id = 1 - old_id
    # A fixed start tests B beside an existing obstacle. It cannot
    # certify that A could drive to that point or supply a handoff.
    fixed = args.parked_a is not None
    placed = None
    if fixed:
        point = np.asarray(args.parked_a)
        placed = fixture(pad, point, math.atan2(*(center - point)[::-1]))
        placed["payload_id"] = new_id
    solo_capture = args.solo and args.leg == "capture"
    solo_delivery = args.solo and args.leg == "delivery"
    if args.out and not solo_delivery:
        (args.out / "waiting.json").write_text(json.dumps(waiting, indent=2) + "\n")
    error = {
        "center": (0, 0, 0),
        "edge": (0, 0, 0),
        "back": (0.015, -0.015, 5),
        "oblique": (0.02, -0.01, 4.6),
    }[args.case]
    error = previous_error if args.previous else args.wait_error or error
    scenario = dict(
        case="custom" if args.pose else args.case,
        landing_enu_deg=[east, north, degrees],
        support_clearance_m=support_gap(pad, center, yaw),
        camera=args.camera,
        post_release=args.post_release,
        tracked=args.tracked,
        fallback_gap_m=args.fallback_gap,
        rear_mu=args.rear_mu,
        encoder_scale=args.encoder_scale,
        gyro_bias=args.gyro_bias,
        camera_z=args.camera_z,
        hfov_deg=math.degrees(camera_hfov),
        camera_yaw_deg=args.camera_yaw_deg,
        camera_pitch_deg=args.camera_pitch_deg,
        camera_roll_deg=args.camera_roll_deg,
        image_size=[args.width, image_height],
        corner=("point" if args.waiting_enu is not None else args.corner)
        if not args.previous
        else ("n" if initial[1] >= 0 else "s") + ("e" if initial[0] >= 0 else "w"),
        previous=str(args.previous) if args.previous else None,
        delivery_id=new_id,
        capture_id=old_id,
        wait_error=error,
        drop=args.drop,
        drop_leg=args.drop_leg,
        waiting_enu_m=None if solo_delivery else initial.tolist(),
        parked_a_m=args.parked_a,
        solo=args.solo,
        workload=str(args.workload) if args.workload else None,
        mips=args.mips,
        run=args.leg,
        fps=args.fps,
        phase_ms=args.phase_ms,
        delay_ms=args.delay_ms,
    )
    # Both rovers use the selected lens and clearance profile. Rebuild B's
    # route with the measured parked record when A finishes.
    calibration = Calibration(standard_lens=args.tracked, fallback_gap_m=args.fallback_gap)
    try:
        initial_pilot = prepare(
            lib,
            pad,
            center,
            yaw,
            payload_id=old_id if solo_capture or fixed else new_id,
            parked=waiting if solo_capture or fixed else None,
            peer=placed if fixed else (None if args.solo else waiting),
            calibration=calibration,
        )
        try:
            inside_pad(initial_pilot.landing, 0.035)
            if scenario["support_clearance_m"] < 0.035:
                raise ValueError("Frame supports too close to a surveyed edge")
        except ValueError as exc:
            if not (args.unsupported_camera_test or args.post_release):
                raise
            scenario["camera_stress_only"] = str(exc)
    except ValueError as exc:
        return dict(
            **scenario,
            passed=False,
            checks={},
            required_gap_m=None,
            legs=[planning_hold(exc)],
        ), []
    # Match a known, level release when testing the ground route alone.
    # The normal landing test retains its 18 mm lateral deployment error.
    release = center + rot @ (np.array(RELEASE[:2]) + [0, 0 if args.post_release else 0.018])
    parked_pose = initial + error[:2], initial_heading + math.radians(error[2])
    new = None
    rover_yaw = yaw
    if solo_capture:
        release, rover_yaw = parked_pose
    elif fixed:
        release = point
        new = placed
        rover_yaw = placed["parked_heading_enu_rad"]
    elif args.leg == "capture":
        release = initial_pilot.landing.enu(initial_pilot.target)
        new = fixture(pad, release, math.atan2(*(center - release)[::-1]))
        new["payload_id"] = new_id
        rover_yaw = new["parked_heading_enu_rad"]
    detector = Detector(families="tag36h11", quad_decimate=1.0)
    camera = FrontCamera(
        load_tag_map(PACKAGE / "config/aircraft_apriltag_map.yaml"),
        [0.058, 0, args.camera_z],
        yaw_rad=camera_yaw,
        pitch_rad=math.radians(args.camera_pitch_deg),
        roll_rad=math.radians(args.camera_roll_deg),
    )
    trace = []
    legs = []
    with server(
        folder,
        pad,
        center,
        release,
        yaw,
        lib,
        peer_pose=None if args.solo else parked_pose,
        rover_yaw=rover_yaw,
        camera_hz=args.fps,
        camera_hfov=camera_hfov,
        image_width=args.width,
        image_height=image_height,
        camera_yaw=camera_yaw,
        camera_pitch=camera.pitch_rad,
        camera_roll=camera.roll_rad,
        camera_z=args.camera_z,
        rear_mu=args.rear_mu,
        phase_ms=args.phase_ms,
    ) as world:
        pilot = None
        close_release = initial_pilot.peer_floor < 0.27
        if args.leg != "capture" or solo_capture:
            result, new = run_leg(
                world,
                initial_pilot,
                pad,
                center,
                yaw,
                args,
                detector,
                camera,
                folder,
                trace,
                recording,
            )
            legs.append(result)
        # Commit the simulated handoff before planning B, even if B
        # cannot drive or the camera image archive was not requested.
        if args.out and new is not None and args.leg != "capture":
            (args.out / "parked.json").write_text(json.dumps(new, indent=2) + "\n")
        if new is not None and args.leg != "delivery":
            try:
                pilot = (
                    initial_pilot
                    if fixed
                    else prepare(
                        lib,
                        pad,
                        center,
                        yaw,
                        payload_id=old_id,
                        parked=waiting,
                        peer=new,
                        calibration=calibration,
                    )
                )
                if args.leg == "exchange":
                    confirm_peer(new, pilot, telemetry(pad, center, yaw, world.ns), after_us=1)
            except ValueError as exc:
                legs.append(planning_hold(exc, "capture"))
            else:
                world.peer.ns = world.ns
                result, _ = run_leg(
                    world.peer,
                    pilot,
                    pad,
                    center,
                    yaw,
                    args,
                    detector,
                    camera,
                    folder,
                    trace,
                    recording,
                )
                legs.append(result)
        checks = (
            score(None, world, pad, center, yaw)
            if solo_capture
            else score(
                world,
                world.peer,
                pad,
                center,
                yaw,
                close_pass=(
                    initial_pilot.close_pass
                    or close_release
                    or (args.leg == "exchange" and pilot is not None and pilot.close_pass)
                ),
                blocked_waiter=(
                    args.leg == "exchange"
                    and initial_pilot.delivery_only
                    and not any(leg["leg"] == "capture" and leg["elapsed_s"] for leg in legs)
                ),
            )
        )
        info = world.sensors["info"]
    return dict(
        **scenario,
        required_gap_m=None if solo_capture or fixed else initial_pilot.park_gap_m,
        k=list(info.intrinsics.k),
        d=list(info.distortion.k),
        target_enu_m=initial_pilot.landing.enu(initial_pilot.target).tolist(),
        legs=legs,
        checks=checks,
        passed=all(x["result"] == "pass" for x in legs),
    ), trace


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--fps", type=int, required=True, choices=range(1, 31))
    parser.add_argument("--phase-ms", type=int, default=0, help="Drive clock offset in [0,99] ms")
    parser.add_argument(
        "--delay-ms", type=int, default=0, help="Modeled exposure-to-result latency"
    )
    situation = parser.add_mutually_exclusive_group()
    situation.add_argument("--case", choices=CASES, default="center")
    situation.add_argument("--pose", type=float, nargs=3, metavar=("EAST_M", "NORTH_M", "YAW_DEG"))
    parser.add_argument(
        "--camera-z", type=float, default=0.05, help="Lens Z above the rover base, metres"
    )
    parser.add_argument(
        "--tracked", action="store_true", help="Standard forward-facing companion delivery"
    )
    parser.add_argument(
        "--unsupported-camera-test",
        action="store_true",
        help="Opt in to camera-only trials on a level fixture outside the pad support envelope",
    )
    parser.add_argument(
        "--post-release",
        action="store_true",
        help="Test ground motion from the nominal dock on a level fixture, ignoring aircraft support",
    )
    parser.add_argument("--encoder-scale", type=float, nargs=2, default=[1.0, 1.0])
    parser.add_argument(
        "--gyro-bias", type=float, default=0.0, help="Constant z rate bias in rad/s"
    )
    parser.add_argument(
        "--rear-mu", type=float, default=0.05, help="Effective rear contact friction"
    )
    parser.add_argument("--width", type=int, choices=(640, 800, 960, 1024, 1280), default=1280)
    waiting = parser.add_mutually_exclusive_group()
    waiting.add_argument(
        "--previous",
        type=Path,
        help="Use an earlier camera trial with --record as the parked rover",
    )
    waiting.add_argument("--corner", choices=("nw", "ne", "se", "sw"), default="nw")
    waiting.add_argument(
        "--waiting-enu",
        type=float,
        nargs=2,
        metavar=("EAST_M", "NORTH_M"),
        help="Saved rover center relative to the surveyed pad center. Apply --wait-error only to the simulated body.",
    )
    parser.add_argument(
        "--parked-a",
        type=float,
        nargs=2,
        metavar=("EAST_M", "NORTH_M"),
        help="For --leg capture, hold A at this pad coordinate throughout B's drive.",
    )
    parser.add_argument(
        "--wait-error", type=float, nargs=3, metavar=("EAST_M", "NORTH_M", "YAW_DEG")
    )
    parser.add_argument("--drop", type=float, nargs=2, metavar=("FROM_S", "UNTIL_S"))
    parser.add_argument("--drop-leg", choices=["delivery", "capture"], default="delivery")
    parser.add_argument(
        "--record", action="store_true", help="Save the lossless camera input for ARM replay"
    )
    parser.add_argument("--camera-pitch-deg", type=float, default=0)
    parser.add_argument("--camera-roll-deg", type=float, default=0)
    parser.add_argument("--fallback-gap", type=float, default=Calibration().fallback_gap_m)
    parser.add_argument("--camera", choices=LENSES, default="legacy")
    parser.add_argument(
        "--camera-yaw-deg", type=float, default=0.0, help="Lens left of chassis forward"
    )
    parser.add_argument(
        "--workload", type=Path, help="ARM replay ticks.csv for modeled detector service"
    )
    parser.add_argument("--mips", type=float, help="Assumed million guest instructions per second")
    parser.add_argument("--leg", choices=["delivery", "capture", "exchange"], default="exchange")
    parser.add_argument(
        "--solo", action="store_true", help="Run a single delivery or capture with no second rover"
    )
    parser.add_argument(
        "--out", type=Path, help="New folder for the JSON result and tick-by-tick CSV"
    )
    parser.add_argument(
        "--photos", action="store_true", help="Save one original Gazebo frame per phase"
    )
    args = parser.parse_args()
    if not 0 <= args.delay_ms <= 150 or not 0 <= args.phase_ms < 100:
        parser.error("Use delay 0–150 ms and controller offset 0–99 ms")
    if (
        not all(0.5 <= v <= 1.5 for v in args.encoder_scale)
        or not -1 <= args.gyro_bias <= 1
        or not 0 <= args.rear_mu <= 2
    ):
        parser.error("Check slip and bias parameters")
    if not 0 < args.camera_z < 0.25:
        parser.error("Check camera height above the base")
    if (
        not -180 <= args.camera_yaw_deg <= 180
        or args.pose
        and not all(map(math.isfinite, args.pose))
    ):
        parser.error("Check the camera angle and landing coordinates")
    if (args.mips is None) != (args.workload is None) or (
        args.mips is not None and not 0 < args.mips < math.inf
    ):
        parser.error("Supply --workload and positive finite --mips together")
    if (args.photos or args.record) and not args.out:
        parser.error("Saving images requires --out")
    if args.drop and not 0 <= args.drop[0] < args.drop[1] <= 112:
        parser.error("Specify a finite increasing outage interval")
    if args.solo and (args.leg == "exchange" or (args.leg == "delivery" and args.wait_error)):
        parser.error("--solo requires a single leg. Only a waiting rover has a parking error.")
    if args.waiting_enu is not None and (
        not all(map(math.isfinite, args.waiting_enu)) or (args.solo and args.leg == "delivery")
    ):
        parser.error("Supply a finite waiting position for a mission with a waiting rover")
    if args.parked_a is not None and (
        args.solo or args.leg != "capture" or not all(map(math.isfinite, args.parked_a))
    ):
        parser.error("--parked-a needs two finite values and a two-rover --leg capture")
    if args.previous and (args.wait_error or args.leg != "exchange"):
        parser.error("Use a recorded stop instead of a corner, offset or single-leg test")
    if args.wait_error and not all(map(math.isfinite, args.wait_error)):
        parser.error("Supply finite parked position errors")
    if args.out:
        args.out.mkdir(exist_ok=False, parents=True)
    recording = ZipFile(args.out / "camera.zip", "x") if args.record else nullcontext()
    with TemporaryDirectory() as name, recording as images:
        report, trace = run(args, Path(name), images)
    result = json.dumps(report, indent=2, allow_nan=False)
    if args.out:
        if trace:
            with (args.out / "trace.csv").open("w", newline="") as stream:
                writer = csv.DictWriter(stream, fieldnames=trace[0].keys())
                writer.writeheader()
                writer.writerows(trace)
        (args.out / "result.json").write_text(result + "\n")
    print(result, flush=True)
    if not report["passed"]:
        raise SystemExit(2)


if __name__ == "__main__":
    main()
