"""Replay the exchange's recorded sensors on one Linux core without actuating hardware."""

import argparse
import csv
import ctypes
import json
import math
import os
import platform
import resource
from collections import Counter
from pathlib import Path
from tempfile import TemporaryDirectory
from time import perf_counter_ns, process_time_ns
from zipfile import ZipFile

# Set these before importing NumPy, including when using the ARM counter.
os.environ["OPENBLAS_NUM_THREADS"] = os.environ["OMP_NUM_THREADS"] = "1"

import cv2
import numpy as np
from autopark import (
    PACKAGE,
    Calibration,
    Detector,
    FrontCamera,
    Survey,
    build_drive,
    decode_rgb,
    load_tag_map,
    prepare,
    telemetry,
)
from foxglove_schemas_protobuf.CompressedImage_pb2 import CompressedImage
from mcap.reader import make_reader

# Gazebo CameraInfo for the 1280 x 960 payload_pwm sensor.
K = [539.9363327026367, 0, 640, 0, 539.9363708496094, 480, 0, 0, 1]
D = [0.0] * 5
NS_PER_MS = 1_000_000


def samples(path):
    """Stream one lossless image and its feedback. No ground-truth fields enter the pilot."""
    with (path / "exchange.mcap").open("rb") as stream:
        messages = make_reader(stream, validate_crcs=True).iter_messages(
            topics=["/rover/camera", "/exchange"], log_time_order=False
        )
        pending = None
        for _, channel, msg in messages:
            if channel.topic == "/rover/camera":
                if pending is not None:
                    raise ValueError("Unpaired image")
                pending = msg
                continue
            row = json.loads(msg.data)
            if pending is None or pending.log_time != msg.log_time or row["sim_ns"] != msg.log_time:
                raise ValueError("Mismatched image and feedback timestamps")
            png = CompressedImage.FromString(pending.data)
            if png.format != "png" or png.timestamp.ToNanoseconds() != msg.log_time:
                raise ValueError("Expected lossless, timestamped camera frames")
            bgr = cv2.imdecode(np.frombuffer(png.data, np.uint8), cv2.IMREAD_COLOR)
            if bgr is None or bgr.shape != (960, 1280, 3):
                raise ValueError("Expected the calibrated 1280 x 960 payload_pwm camera")
            yield row, cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)
            pending = None
        if pending is not None:
            raise ValueError("Missing last sample")


def camera_ticks(path, info):
    """Reproduce camera_rate's original shutter, drive and feedback clocks."""
    width, height = info["image_size"]
    with ZipFile(path / "camera.zip") as images, (path / "trace.csv").open() as stream:
        used = set()
        for raw in csv.DictReader(stream):
            stamp = int(raw["tick_ns"])
            image = None
            ns = stamp
            if raw["used_ns"]:
                ns = int(raw["used_ns"])
                key = f"{raw['leg']}-{ns}.png"
                if key in used or ns > stamp:
                    raise ValueError("Duplicate or future exposure")
                used.add(key)
                data = np.frombuffer(images.read(key), np.uint8)
                bgr = cv2.imdecode(data, cv2.IMREAD_COLOR)
                if bgr is None or bgr.shape != (height, width, 3):
                    raise ValueError("Missing or uncalibrated frame")
                image = cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)
            yield (
                dict(
                    sim_ns=ns,
                    clock_ns=stamp,
                    time_s=stamp / 1e9,
                    leg=raw["leg"],
                    phase=raw["phase"],
                    left_ticks=int(raw["left_ticks"]),
                    right_ticks=int(raw["right_ticks"]),
                    left_rad_s=float(raw["left_rad_s"]),
                    right_rad_s=float(raw["right_rad_s"]),
                    gyro_rad_s=float(raw["gyro_rad_s"]),
                ),
                image,
            )
        if len(used) != len(images.infolist()):
            raise ValueError("Extra frames in recording")


def timing(values):
    return {
        k: round(float(np.percentile(values, p)), 3)
        for k, p in [("p50", 50), ("p95", 95), ("p99", 99), ("max", 100)]
    }


def instruction_budget(file, trace):
    with file.open() as stream:
        for (vision, control), tick in zip(csv.reader(stream), trace, strict=True):
            tick["vision_insns"] = int(vision)
            tick["pilot_insns"] = int(control)
    per_image = [(t["vision_insns"] + t["pilot_insns"]) / 1e6 for t in trace if t["process"]]
    if not per_image or min(per_image) < 1:
        raise ValueError("Invalid ARM counts, check the single-threaded marker trace")
    return dict(
        image_tick_million=timing(per_image),
        pilot_million=timing([t["pilot_insns"] / 1e6 for t in trace]),
        average_million_per_s=round(
            sum(t["vision_insns"] + t["pilot_insns"] for t in trace) * 10 / len(trace) / 1e6, 2
        ),
    )


def replay(args, library, folder):
    parked = json.loads(args.parked.read_text())
    survey = Survey(parked["dlz_corners_deg"])
    if (args.run / "camera.zip").is_file():
        data = json.loads((args.run / "result.json").read_text())
        if data["run"] != "exchange" or not data["passed"] or data["drop"]:
            raise ValueError("Replay a complete exchange without artificial outages")
        x, y, heading = data["landing_enu_deg"]
        info = dict(
            corners=survey.corners,
            aircraft=[x, y],
            yaw=math.radians(heading),
            delivery_id=data.get("delivery_id", 0),
            capture_id=data.get("capture_id", 1),
        )
        frames = camera_ticks(args.run, data)
        k, d = data["k"], data["d"]
        pitch, roll = (
            math.radians(data.get("camera_pitch_deg", 0)),
            math.radians(data.get("camera_roll_deg", 0)),
        )
        cam_z, cam_yaw = data["camera_z"], math.radians(data["camera_yaw_deg"])
        calib = Calibration(
            standard_lens=data["tracked"],
            fallback_gap_m=data.get("fallback_gap_m", Calibration().fallback_gap_m),
        )
        height = data["image_size"][1]
    else:
        info = json.loads((args.run / "summary.json").read_text())
        if info.get("source") == "camera_rate":
            raise ValueError("Use the original --record directory to keep all drive ticks")
        frames = samples(args.run)
        k, d = K, D
        pitch = roll = 0.0
        cam_z, cam_yaw = 0.05, 0.0
        calib = Calibration()
        height = 960
    from payload.tag_image import band

    start_y, end_y = band(height, k, pitch, roll)
    image_height = height if args.full_frame else end_y - start_y
    if not np.allclose(survey.corners, info["corners"], atol=1e-4, rtol=0):
        raise ValueError("Recording and previous delivery use different surveys")
    center = np.array(info["aircraft"])
    yaw = info["yaw"]
    if info["delivery_id"] == info["capture_id"] or parked["payload_id"] != info["capture_id"]:
        raise ValueError("Expected a distinct payload from the earlier flight")
    detector = Detector(families="tag36h11", quad_decimate=args.decimate, nthreads=1)
    camera = FrontCamera(
        load_tag_map(PACKAGE / "config/aircraft_apriltag_map.yaml"),
        [0.058, 0, cam_z],
        yaw_rad=cam_yaw,
        pitch_rad=pitch,
        roll_rad=roll,
    )
    trace = []
    active = None
    legs = []
    plans = []
    for row, rgb in frames:
        leg = row["leg"]
        ns = row["sim_ns"]
        now = row["time_s"]
        if leg != active:
            start = perf_counter_ns()
            if leg == "delivery" and not active:
                pilot = prepare(
                    library,
                    survey,
                    center,
                    yaw,
                    payload_id=info["delivery_id"],
                    peer=parked,
                    calibration=calib,
                )
            elif leg == "capture" and active == "delivery":
                # Preserve the recorded handoff if a diagnostic mode changes a decision.
                peer = json.loads((args.run / "parked.json").read_text())
                pilot = prepare(
                    library,
                    survey,
                    center,
                    yaw,
                    payload_id=info["capture_id"],
                    parked=parked,
                    peer=peer,
                    calibration=calib,
                )
            else:
                raise ValueError("Expected delivery followed by capture")
            plans.append((perf_counter_ns() - start) / NS_PER_MS)
            active = leg
            legs.append(leg)
        ticks = (row["left_ticks"], row["right_ticks"])
        gyro = row["gyro_rad_s"]
        plane = telemetry(survey, center, yaw, row.get("clock_ns", ns))
        process = rgb is not None and (
            args.every_frame or row.get("rejection") != "Between camera updates"
        )
        cpu = process_time_ns()
        start = perf_counter_ns()
        if args.counts:
            os.getuid()
        tags, vision, _ = decode_rgb(
            rgb, ns, k, d, detector, camera, pilot, process=process, crop=not args.full_frame
        )
        if args.counts:
            os.geteuid()
        split = perf_counter_ns()
        cmd = pilot.step(now, ticks, gyro, plane, vision, (round(now * 1e9) - ns) / 1e9)
        if args.counts:
            os.getgid()
        end = perf_counter_ns()
        cpu_ms = (process_time_ns() - cpu) / NS_PER_MS
        mismatch = max(abs(x - y) for x, y in zip(cmd, (row["left_rad_s"], row["right_rad_s"])))
        trace.append(
            dict(
                ns=ns,
                leg=leg,
                phase=pilot.phase,
                process=process,
                tags=len(tags),
                fix=bool(pilot.fix),
                pose=vision is not None,
                phase_matches=pilot.phase == row["phase"],
                command_error_rad_s=mismatch,
                cpu_ms=cpu_ms,
                vision_ms=(split - start) / NS_PER_MS,
                pilot_ms=(end - split) / NS_PER_MS,
                total_ms=(end - start) / NS_PER_MS,
            )
        )
    if legs != ["delivery", "capture"]:
        raise ValueError("Incomplete exchange")
    return trace, plans, image_height


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "run", type=Path, help="camera_rate.py --record or exchange.mcap run folder"
    )
    parser.add_argument("--parked", type=Path, help="Previous flight's parked.json")
    parser.add_argument("--out", type=Path, required=True, help="New results folder")
    parser.add_argument(
        "--library", type=Path, help="Prebuilt parking_api library for this architecture"
    )
    parser.add_argument("--counts", type=Path, help="ARM instruction trace opened by arm_counter.c")
    parser.add_argument("--full-frame", action="store_true")
    parser.add_argument("--every-frame", action="store_true")
    parser.add_argument("--decimate", type=float, choices=[1, 1.5, 2], default=1.0)
    args = parser.parse_args()
    if not args.parked:
        args.parked = (
            args.run / "waiting.json"
            if (args.run / "camera.zip").is_file()
            else args.run.parent / "first-landing/parked.json"
        )
    if args.counts and platform.machine() != "aarch64":
        parser.error("The QEMU counter requires an AArch64 Linux guest")
    cv2.setNumThreads(1)
    os.sched_setaffinity(0, {min(os.sched_getaffinity(0))})
    args.out.mkdir(parents=True, exist_ok=False)
    with TemporaryDirectory() as directory:
        folder = Path(directory)
        library = ctypes.CDLL(str(args.library.resolve())) if args.library else build_drive(folder)
        trace, plans, image_height = replay(args, library, folder)
    frames = [t for t in trace if t["process"]]
    report = dict(
        architecture=platform.machine(),
        image_height=image_height,
        decimate=args.decimate,
        every_frame=args.every_frame,
        ticks=len(trace),
        frames=len(frames),
        frames_with_tags=sum(bool(t["tags"]) for t in frames),
        poses=sum(t["pose"] for t in frames),
        fixes=sum(t["fix"] for t in frames),
        phase_mismatches=sum(not t["phase_matches"] for t in trace),
        max_command_error_rad_s=max(t["command_error_rad_s"] for t in trace),
        terminal_phases={
            leg: next(t["phase"] for t in reversed(trace) if t["leg"] == leg)
            for leg in ("delivery", "capture")
        },
        phases=dict(Counter(t["phase"] for t in trace)),
    )
    if not frames:
        raise ValueError("No frames processed")
    if args.counts:
        report["instructions"] = instruction_budget(args.counts, trace)
    else:
        report.update(
            cpu=next(iter(os.sched_getaffinity(0))),
            peak_rss_mib=round(resource.getrusage(resource.RUSAGE_SELF).ru_maxrss / 1024, 1),
            controller_hz=10,
            planning_ms=[round(x, 2) for x in plans],
            image_tick_ms=timing([t["total_ms"] for t in frames]),
            vision_ms=timing([t["vision_ms"] for t in frames]),
            pilot_ms=timing([t["pilot_ms"] for t in trace]),
            cpu_ms_per_s_at_replay_rate=round(sum(t["cpu_ms"] for t in trace) * 10 / len(trace), 2),
            image_ticks_over_50_ms=sum(t["total_ms"] > 50 for t in frames),
        )
    with (args.out / "ticks.csv").open("x", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=trace[0].keys())
        writer.writeheader()
        writer.writerows(trace)
    result = json.dumps(report, indent=2, allow_nan=False)
    (args.out / "result.json").write_text(result + "\n")
    print(result)


if __name__ == "__main__":
    main()
