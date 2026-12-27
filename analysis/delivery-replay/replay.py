# /// script
# requires-python = ">=3.11"
# dependencies = ["numpy", "opencv-python-headless", "pyyaml", "pupil-apriltags", "geographiclib",
#                 "mcap", "mcap-protobuf-support", "foxglove-schemas-protobuf"]
# ///
"""Run the delivery estimator on timestamped Gazebo images, then compare to simulator truth."""

import argparse
import base64
import csv
import gzip
import json
import math
import sys
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
from xml.etree import ElementTree as ET

import cv2
import numpy as np
from geographiclib.geodesic import Geodesic
from parking import check_stop, margins, validate_route
from pupil_apriltags import Detector

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
PACKAGE = ROOT / "ros_ws/src/sae/payload"
sys.path.insert(0, str(PACKAGE))

from payload.delivery import Aircraft, Delivery, FrontCamera  # noqa: E402
from payload.tag_map import load_tag_map  # noqa: E402


def stamp(message):
    t = message["header"]["stamp"]
    return int(t.get("sec", 0)) * 10**9 + t.get("nsec", 0)


def messages(path):
    compressed = path.with_suffix(".jsonl.gz")
    source = compressed if compressed.exists() else path
    with (gzip.open if source.suffix == ".gz" else open)(source, "rb") as stream:
        for line in stream:
            if line.strip():
                yield json.loads(line)


def load_truth(directory):
    poses = {}
    for msg in messages(directory / "poses.jsonl"):
        rover = next(p for p in msg["pose"] if p["name"] == "payload_0")
        q = rover["orientation"]
        yaw = 2 * math.atan2(q.get("z", 0), q["w"])
        poses[stamp(msg)] = [rover["position"].get(k, 0) for k in "xy"] + [yaw]
    times = sorted(poses)
    return np.array(times), np.array([poses[t] for t in times])


def detect(detector, rgb):
    for tag in detector.detect(cv2.cvtColor(rgb, cv2.COLOR_RGB2GRAY)):
        yield SimpleNamespace(
            id=tag.tag_id,
            family=tag.tag_family.decode(),
            hamming=tag.hamming,
            decision_margin=tag.decision_margin,
            corners=[SimpleNamespace(x=x, y=y) for x, y in tag.corners],
        )


def process(directory):
    world = ET.parse(ROOT / "gz-models/worlds/payload_aircraft.sdf").find("world")
    model = ET.parse(ROOT / "gz-models/models/advanced_aircraft/model.sdf")
    origin = list(map(float, world.findtext("include/pose").split()))
    assert origin[3:] == [0, 0, 0]
    tag = model.find(".//visual[@name='tag_21_front_spar']/pose")
    spar_xy = np.array(origin[:2]) + np.array(list(map(float, tag.text.split()[:2])))
    lat = float(world.findtext("spherical_coordinates/latitude_deg"))
    lon = float(world.findtext("spherical_coordinates/longitude_deg"))
    times, poses = load_truth(directory)
    # Center this simulated pad on the aircraft model. This is a test fixture.
    centered = poses[:, :2] - origin[:2]
    validate_route(centered)
    spar_offset = spar_xy - origin[:2]
    info = next(messages(directory / "info.jsonl"))
    camera = FrontCamera(
        load_tag_map(PACKAGE / "config/aircraft_apriltag_map.yaml"), [0.058, 0, 0.05]
    )
    detector = Detector(families="tag36h11", quad_decimate=1.0)
    # Synthetic aircraft antenna at the example GPS fix. Map +X east, +Y north.
    # The antenna sits 5 cm east and 10 cm north of the front spar in this fixture.
    s = math.sqrt(0.5)
    delivery = Delivery(0, [-0.30, 0.10, -0.05], [s, 0, s, 0])
    frames = []
    last = -1
    for msg in messages(directory / "images.jsonl"):
        ns = stamp(msg)
        if ns == last:
            continue
        if ns < last or ns < times[0] or ns > times[-1]:
            raise ValueError("Out-of-order camera frame or missing simulator truth")
        last = ns
        now = ns / 1e9
        rgb = np.frombuffer(base64.b64decode(msg["data"]), np.uint8).reshape(
            msg["height"], msg["width"], 3
        )
        tags = list(detect(detector, rgb))
        aircraft = Aircraft(lat, lon, 6, ns // 1000, ns // 1000, (0.5, -0.5, 0.5, 0.5))
        fix = None
        reason = ""
        try:
            base, ids = camera.locate(tags, info["intrinsics"]["k"], info["distortion"]["k"])
            fix = delivery.observe(ns, now, aircraft, base, ids)
        except (ValueError, cv2.error) as exc:
            delivery.samples.clear()
            reason = str(exc)

        # No simulator pose reaches the estimator. Score only after it returns.
        j = np.searchsorted(times, ns)
        if times[j] != ns and times[j] - times[j - 1] > 100_000_000:
            raise ValueError("Gap in Gazebo pose stream exceeds 100 ms")
        xy = np.array([np.interp(ns, times, axis) for axis in centered.T])
        yaw = np.interp(ns, times, poses[:, 2])
        x, y = xy - spar_offset
        gap, edge = margins(xy)
        east, north = x - 0.05, y - 0.10
        expected = Geodesic.WGS84.Direct(
            lat, lon, math.degrees(math.atan2(east, north)), math.hypot(east, north)
        )
        error = None
        if fix:
            error = (
                1000
                * Geodesic.WGS84.Inverse(
                    expected["lat2"], expected["lon2"], fix["latitude_deg"], fix["longitude_deg"]
                )["s12"]
            )
        row = dict(
            sim_ns=ns,
            time_s=round((ns - frames[0]["sim_ns"]) / 1e9, 6) if frames else 0.0,
            tags=" ".join(str(i) for i in sorted(t.id for t in tags)),
            used_tags=" ".join(map(str, ids)) if fix else "",
            valid=bool(fix),
            rejection=reason,
            truth_x_m=float(x),
            truth_y_m=float(y),
            dlz_x_m=float(xy[0]),
            dlz_y_m=float(xy[1]),
            yaw_rad=float(yaw),
            plane_gap_m=gap,
            edge_gap_m=edge,
            estimated_dlz_x_m=float(base[0] + spar_offset[0]) if fix else None,
            estimated_dlz_y_m=float(base[1] + spar_offset[1]) if fix else None,
            estimate_x_m=float(base[0]) if fix else None,
            estimate_y_m=float(base[1]) if fix else None,
            truth_lat_deg=expected["lat2"],
            truth_lon_deg=expected["lon2"],
            latitude_deg=fix["latitude_deg"] if fix else None,
            longitude_deg=fix["longitude_deg"] if fix else None,
            error_mm=error,
            saved=False,
        )
        boxes = {str(t.id): [[round(p.x, 2), round(p.y, 2)] for p in t.corners] for t in tags}
        ok, png = cv2.imencode(".png", rgb[:, :, ::-1], [cv2.IMWRITE_PNG_COMPRESSION, 4])
        if not ok:
            raise RuntimeError("Could not encode camera frame")
        frames.append(dict(**row, boxes=boxes, png=base64.b64encode(png).decode()))
    if len(frames) < 80 or frames[0]["truth_x_m"] - frames[-1]["truth_x_m"] < 0.5:
        raise ValueError("Incomplete reverse maneuver")
    # One explicit park request at the end. No best-frame selection or retries.
    if not frames[-1]["valid"]:
        raise ValueError("Lost the front tags at the corner")
    check_stop(base[:2] + spar_offset)
    with TemporaryDirectory() as folder:
        record = json.loads(delivery.park(last / 1e9, folder).read_text())
    frames[-1]["saved"] = True
    assert frames[-1]["latitude_deg"] == record["latitude_deg"]
    assert frames[-1]["longitude_deg"] == record["longitude_deg"]
    record["simulation_only"] = True
    return frames, record


def summary(frames):
    good = [f for f in frames if f["valid"]]
    errors = [f["error_mm"] for f in good]
    return dict(
        frames=len(frames),
        valid=len(good),
        first_s=good[0]["time_s"],
        duration_s=frames[-1]["time_s"],
        median_mm=float(np.median(errors)),
        peak_mm=max(errors),
        parked_mm=frames[-1]["error_mm"],
        travel_m=sum(
            math.hypot(a["dlz_x_m"] - b["dlz_x_m"], a["dlz_y_m"] - b["dlz_y_m"])
            for a, b in zip(frames, frames[1:])
        ),
        min_edge_m=min(f["edge_gap_m"] for f in frames),
        final_gap_m=frames[-1]["plane_gap_m"],
        final_range_m=math.hypot(frames[-1]["truth_x_m"], frames[-1]["truth_y_m"]),
    )


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("directory", type=Path, help="Output from capture.sh")
    args = parser.parse_args()
    frames, record = process(args.directory)
    stats = summary(frames)
    print(stats)
    output = HERE / "dist"
    output.mkdir(exist_ok=True)
    (output / "parked.json").write_text(json.dumps(record, indent=2) + "\n", encoding="utf-8")
    with (HERE / "samples.csv").open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(
            stream,
            [k for k in frames[0] if k not in ("boxes", "png")],
            extrasaction="ignore",
            lineterminator="\n",
        )
        writer.writeheader()
        writer.writerows(frames)
    from export import write_replays

    write_replays(output, frames, stats)


if __name__ == "__main__":
    main()
