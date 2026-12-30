"""Measure camera mounting against the installed aircraft from stationary reference poses."""

import argparse
import csv
import json
import math
import sys
from pathlib import Path
from zipfile import ZipFile

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "ros_ws/src/sae/payload"))

# isort: split
from payload.capture import capture_pose
from payload.delivery import FINS, FRONT, SPAR, FrontCamera, vector
from payload.dlz import SPAR_OFFSET, planar_rotation
from payload.tag_image import detect
from payload.tag_map import load_tag_map

PACKAGE = Path(__file__).resolve().parents[2] / "ros_ws/src/sae/payload"


def measurements(file):
    data = json.loads(file.read_text(encoding="utf8"))
    seen = set()
    rows = []
    for sample in data["samples"]:
        path = (file.parent / sample["image"]).resolve(strict=True)
        if path in seen:
            raise ValueError(f"Use a separate photograph for each measurement: {path}")
        seen.add(path)
        rows.append((sample["use"], sample["pose"], cv2.imread(str(path), cv2.IMREAD_GRAYSCALE)))
    return data, rows


def fixture(runs):
    """Use simulator truth for static calibration fixtures only. Skip all driving frames."""
    rows = []
    model = None
    for number, run in enumerate(runs):
        data = json.loads((run / "result.json").read_text())
        selected = {key: data[key] for key in ("image_size", "k", "d")}
        if model is not None and selected != model:
            raise ValueError("Check camera model across recordings")
        model = selected
        if not data["passed"] or len(data["legs"]) != 2:
            raise ValueError("Use a completed two-leg recording")
        east, north, yaw = data["landing_enu_deg"]
        rotation = planar_rotation(math.radians(yaw))
        with (run / "trace.csv").open(newline="") as trace:
            readings = [r for r in csv.DictReader(trace) if r["used_ns"]]
        with ZipFile(run / "camera.zip") as images:
            for leg in ("delivery", "capture"):
                ticks = [r for r in readings if r["leg"] == leg]
                for row, use in zip(
                    (ticks[0], ticks[-1]),
                    ("dock", "park") if leg == "delivery" else ("park", "dock"),
                ):
                    if number == 0 and (leg == "delivery" or use == "park"):
                        use = "fit"
                    xy = np.array([float(row["east_m"]) - east, float(row["north_m"]) - north])
                    angle = math.radians(float(row["yaw_error_deg"]))
                    raw = images.read(f"{leg}-{row['used_ns']}.png")
                    image = cv2.imdecode(np.frombuffer(raw, np.uint8), cv2.IMREAD_COLOR)
                    rows.append((use, [*(rotation.T @ xy), angle], image))
    return dict(**model, base_height_m=0.02237), rows


def board_points(camera, pose, tag_id):
    """Tag corners in the rover base frame at a measured station."""
    xy = planar_rotation(pose[2])
    corners = camera.all_points[tag_id]
    return np.column_stack(
        ((corners[:, :2] + SPAR_OFFSET - pose[:2]) @ xy, corners[:, 2] - camera.expected_z)
    )


def extrinsics(points, pixels, k, d):
    obj = np.ascontiguousarray(points, dtype=float)
    img = np.ascontiguousarray(pixels, dtype=float)
    if np.linalg.matrix_rank(obj - obj.mean(axis=0), tol=0.01) < 3:
        raise ValueError("Insufficient spread. Include more than one range and an oblique view")
    valid, rvec, tvec = cv2.solvePnP(obj, img, k, d, flags=cv2.SOLVEPNP_ITERATIVE)
    if not valid:
        raise ValueError("Could not determine the camera mount")
    axes = cv2.Rodrigues(rvec)[0].T
    offset = -axes @ tvec.ravel()
    forward = axes[:, 2]
    if forward[0] <= 0 or np.min((obj - offset) @ forward) < 0.065:
        raise ValueError("Lens or tag observations face the wrong way")
    yaw = math.atan2(forward[1], forward[0])
    pitch = math.atan2(forward[2], math.hypot(*forward[:2]))
    roll = math.atan2(-axes[2, 0], -axes[2, 1])
    return (
        dict(
            camera_offset_m=offset.tolist(),
            camera_yaw_rad=yaw,
            camera_pitch_rad=pitch,
            camera_roll_rad=roll,
        ),
        rvec,
        tvec,
    )


def calibrate(data, rows):
    from payload.tag_detector import Detector

    k = vector(data["k"], 9).reshape(3, 3)
    d = np.asarray(data["d"], dtype=float)
    size = tuple(data["image_size"])
    if (
        len(size) != 2
        or min(k[0, 0], k[1, 1]) <= 0
        or k[2, 2] != 1
        or not 0 < k[0, 2] < size[0]
        or not 0 < k[1, 2] < size[1]
        or d.ndim != 1
        or d.size not in (0, 4, 5, 8, 12, 14)
        or not np.isfinite(d).all()
    ):
        raise ValueError(
            "Use calibrated intrinsics and OpenCV distortion at the selected resolution"
        )
    tag_map = load_tag_map(PACKAGE / "config/aircraft_apriltag_map.yaml")
    height = float(data["base_height_m"])
    nominal = FrontCamera(tag_map, [0, 0, 0], height)
    detector = Detector(families=nominal.family, nthreads=1, quad_decimate=1.0)
    samples = []
    for use, values, image in rows:
        pose = vector(values, 3)
        if use not in ("fit", "dock", "park") or abs(pose[2]) > math.pi:
            raise ValueError(
                "Each image needs a fit, dock or park role and pose [x m, y m, yaw rad]"
            )
        if image is None or image.shape[1::-1] != size:
            raise ValueError("No image or wrong dimensions")
        tags = [
            t
            for t in detect(detector, image, bgr=True)
            if t.id in FRONT | FINS and t.hamming == 0 and t.decision_margin >= 30
        ]
        ids = [t.id for t in tags]
        if not ids or len(ids) != len(set(ids)) or FINS.issubset(ids):
            raise ValueError(f"Check visibility and identity of tags at {values}")
        points = np.concatenate([board_points(nominal, pose, i) for i in ids])
        pixels = np.array([(p.x, p.y) for t in tags for p in t.corners])
        samples.append((use, pose, image, points, pixels, ids))
    training = [r for r in samples if r[0] == "fit"]
    if (
        len({tuple(r[1]) for r in training}) < 3
        or not {"dock", "park"} <= {r[0] for r in samples}
        or len({i for r in training for i in r[5]}) < 2
    ):
        raise ValueError(
            "Use at least three fit poses with multiple IDs, plus separate dock and park checks"
        )
    params, rvec, tvec = extrinsics(
        np.concatenate([r[3] for r in training]), np.concatenate([r[4] for r in training]), k, d
    )
    camera = FrontCamera(
        tag_map,
        params["camera_offset_m"],
        base_height_m=height,
        yaw_rad=params["camera_yaw_rad"],
        pitch_rad=params["camera_pitch_rad"],
        roll_rad=params["camera_roll_rad"],
    )
    checks = []
    for use, pose, image, obj, img, ids in samples:
        prediction = cv2.projectPoints(obj, rvec, tvec, k, d)[0].reshape(-1, 2)
        max_error = float(np.linalg.norm(prediction - img, axis=1).max())
        check = dict(use=use, ids=ids, max_pixel_error=round(max_error, 3))
        if max_error > 3:
            raise ValueError(
                f"{use} at {pose} misses a corner by {max_error:.2f} px. Check pose, wrap, focus and intrinsics"
            )
        if use != "fit":
            tags = list(
                detect(
                    detector,
                    image,
                    k.ravel(),
                    bgr=True,
                    pitch_rad=camera.pitch_rad,
                    roll_rad=camera.roll_rad,
                )
            )
            base, h, seen = capture_pose(
                camera, tags, k.ravel(), d, pose[:2], pose[2], delivery=use == "park"
            )
            if (use == "park" and len(seen) < 2) or (use == "dock" and SPAR not in seen):
                raise ValueError(f"Missing {use} observation in the actual detector crop")
            check.update(
                xy_mm=round(1000 * math.dist(base[:2] + SPAR_OFFSET, pose[:2]), 3),
                yaw_deg=round(math.degrees(abs(math.remainder(h - pose[2], math.tau))), 3),
            )
        checks.append(check)
    return dict(candidate=dict(base_height_m=height, **params), observations=checks)


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    source = cli.add_mutually_exclusive_group(required=True)
    source.add_argument("--measurements", type=Path)
    source.add_argument("--recordings", type=Path, nargs="+")
    args = cli.parse_args()
    inputs = measurements(args.measurements) if args.measurements else fixture(args.recordings)
    print(json.dumps(calibrate(*inputs), indent=2, allow_nan=False))


if __name__ == "__main__":
    main()
