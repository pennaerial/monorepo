"""Export a camera_rate recording with the exact shutter timestamps to Foxglove and HTML."""

import argparse
import base64
import csv
import json
import math
from pathlib import Path
from types import SimpleNamespace
from zipfile import ZipFile

import cv2
import numpy as np
from autopark import (
    PACKAGE,
    RELEASE,
    Detector,
    FrontCamera,
    decode_rgb,
    load_tag_map,
    planar_rotation,
)
from exchange import export

# isort: split
from payload.dlz import Survey, airframe_gap


def create(folder, out):
    report = json.loads((folder / "result.json").read_text())
    if not report["passed"] or report["run"] != "exchange":
        raise ValueError("Supply a complete camera_rate exchange recorded with --record")
    waiting = json.loads((folder / "waiting.json").read_text())
    parked = json.loads((folder / "parked.json").read_text())
    pad = Survey(waiting["dlz_corners_deg"])
    x, y, degrees = report["landing_enu_deg"]
    yaw = math.radians(degrees)
    center = np.array([x, y])
    rot = planar_rotation(yaw)
    detector = Detector(families="tag36h11", nthreads=1, quad_decimate=1.0)
    camera = FrontCamera(
        load_tag_map(PACKAGE / "config/aircraft_apriltag_map.yaml"),
        [0.058, 0, report["camera_z"]],
        yaw_rad=math.radians(report["camera_yaw_deg"]),
        pitch_rad=math.radians(report.get("camera_pitch_deg", 0)),
        roll_rad=math.radians(report.get("camera_roll_deg", 0)),
    )
    frames = []
    previous = None
    with ZipFile(folder / "camera.zip") as photos, (folder / "trace.csv").open() as stream:
        for row in csv.DictReader(stream):
            prior, previous = previous, row
            if not row["used_ns"]:
                continue
            returning = row["leg"] == "capture"
            if prior is None or prior["leg"] != row["leg"]:
                # At higher rates the first fix can arrive before a previous tick exists.
                # Recreate the pilot's initial estimate without consulting simulator truth.
                xy = rot.T @ (pad.capture_position(waiting) - center) if returning else RELEASE[:2]
                angle = (
                    math.remainder(waiting["parked_heading_enu_rad"] - yaw, math.tau)
                    if returning
                    else RELEASE[2]
                )
                prior = dict(estimate_x=xy[0], estimate_y=xy[1], estimate_yaw=angle)
            ns = int(row["used_ns"])
            png = photos.read(f"{row['leg']}-{ns}.png")
            pixels = cv2.imdecode(np.frombuffer(png, np.uint8), cv2.IMREAD_COLOR)[:, :, ::-1]
            pilot = SimpleNamespace(
                returning=returning,
                tracker=report["tracked"] and not returning,
                xy=np.array([float(prior["estimate_x"]), float(prior["estimate_y"])]),
                yaw=float(prior["estimate_yaw"]),
            )
            tags, vision, _ = decode_rgb(
                pixels, ns, report["k"], report["d"], detector, camera, pilot
            )
            valid = row["accepted"] == "True"
            if sorted(t.id for t in tags) != sorted(json.loads(row["tags"])) or (
                valid and not vision
            ):
                raise ValueError(f"Detector replay differs at exposure {ns}")
            xy = np.array([float(row["east_m"]), float(row["north_m"])])
            est = center + rot @ np.array([float(row["estimate_x"]), float(row["estimate_y"])])
            h = math.radians(float(row["yaw_error_deg"]))
            tick = int(row["tick_ns"])
            frames.append(
                dict(
                    sim_ns=ns,
                    control_ns=tick,
                    time_s=tick / 1e9,
                    age_ms=(tick - ns) / 1e6,
                    leg=row["leg"],
                    phase=row["phase"],
                    tags=" ".join(str(t.id) for t in tags),
                    payload_id=(waiting if returning else parked)["payload_id"],
                    target_distance_m=float(row["error_mm"]) / 1000,
                    dock_heading_error_rad=h,
                    used_tags=" ".join(map(str, vision[3])) if valid else "",
                    rejection=row["why"],
                    valid=valid,
                    dlz_x_m=xy[0],
                    dlz_y_m=xy[1],
                    yaw_rad=math.remainder(h + yaw, math.tau),
                    estimated_dlz_x_m=est[0],
                    estimated_dlz_y_m=est[1],
                    fused_error_mm=math.dist(est, xy) * 1000,
                    plane_gap_m=airframe_gap(rot.T @ (xy - center)),
                    edge_gap_m=pad.edge_gap(xy),
                    left_rad_s=float(row["left_rad_s"]),
                    right_rad_s=float(row["right_rad_s"]),
                    gyro_rad_s=float(row["gyro_rad_s"]),
                    left_ticks=int(row["left_ticks"]),
                    right_ticks=int(row["right_ticks"]),
                    boxes={str(t.id): [[p.x, p.y] for p in t.corners] for t in tags},
                    png=base64.b64encode(png).decode(),
                )
            )
        if len(frames) != len(photos.infolist()):
            raise ValueError("Missing exposure")
    if frames[-1]["phase"] != "ready":
        raise ValueError("No verified final frame")
    stats = dict(
        **report["checks"],
        aircraft=center.tolist(),
        corners=pad.corners.tolist(),
        yaw=yaw,
        waiting=(pad.capture_position(waiting) + report["wait_error"][:2]).tolist(),
        target=report["target_enu_m"],
        dock=(center + rot @ RELEASE[:2]).tolist(),
        delivery_id=parked["payload_id"],
        capture_id=waiting["payload_id"],
        dock_error_mm=report["legs"][-1]["goal_error_mm"],
        dock_yaw_error_deg=report["legs"][-1]["yaw_error_deg"],
        image_size=report["image_size"],
        source="camera_rate",
        fps=report["fps"],
    )
    export(out, frames, stats, parked)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("recording", type=Path)
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    create(args.recording, args.out)
