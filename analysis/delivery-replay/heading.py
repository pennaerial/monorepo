"""Paired landing geometry tests. No flight controller or rover is commanded."""

import argparse
import json
import math
from collections import Counter, defaultdict
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np
from autopark import (
    Survey,
    build_drive,
    example_survey,
    geodetic,
    landing_pose,
    planar_rotation,
    prepare,
)
from exchange import fixture
from mission import support_gap
from payload.dlz import ROVER_RADIUS


def bearing(vector):
    return math.atan2(vector[1], vector[0])


def plan(library, pad, center, yaw, **options):
    try:
        return prepare(library, pad, center, yaw, **options)
    except ValueError as exc:
        if str(exc) not in {
            "No perimeter target with a clear exchange route",
            "No clear initial reverse corridor",
            "No clear approach to the payload side of the spar",
            "Waiting rover beyond acquisition range",
            "Parked rover overlaps aircraft or DLZ margin",
        }:
            raise
        return None


def approaches(library, pad, center, yaw, waiting):
    delivery = plan(library, pad, center, yaw)
    capture = plan(library, pad, center, yaw, payload_id=1, parked=waiting)
    exchange = plan(library, pad, center, yaw, peer=waiting) if delivery and capture else None
    if capture:
        path = np.vstack([capture.xy, capture.route, capture.dock[:2]])
        length = float(np.linalg.norm(np.diff(path, axis=0), axis=1).sum())
    else:
        length = None
    return dict(
        delivery=bool(delivery),
        capture=bool(capture),
        exchange=bool(exchange),
        supports_inside=support_gap(pad, center, yaw) >= 0,
        capture_polyline_m=length,
    )


def axis_yaw(vector):
    """Point aircraft +X out along the dominant pad axis so the dock faces in."""
    x, y = vector
    if abs(x) >= abs(y):
        return 0 if x >= 0 else math.pi
    return math.copysign(math.pi / 2, y)


def policies(center, yaw, waiting):
    # Aircraft +X points away from the dock. All angles below are local
    # mathematical yaw, never a PX4 or compass heading.
    inward = bearing(center) if np.linalg.norm(center) > 1e-6 else yaw
    toward = bearing(center - waiting)
    return {
        "random": yaw,
        "inward": inward,
        "toward_rover": toward,
        "outward": inward + math.pi,
        "halfway": inward + math.remainder(toward - inward, math.tau) / 2,
        "fixed_axis": 0.0,
        "inward_with_deadband": yaw if np.linalg.norm(center) < 0.25 else inward,
        "nearest_axis_inward": axis_yaw(center),
        "axis_with_deadband": yaw if np.linalg.norm(center) < 0.25 else axis_yaw(center),
        "nearest_diagonal_inward": round((inward - math.pi / 4) / (math.pi / 2)) * (math.pi / 2)
        + math.pi / 4,
        "parked_bias": bearing(center - 0.25 * waiting),
    }


def compare(count, turns, folder, corners=False, rotation_deg=0):
    base = example_survey()
    rotation = math.radians(rotation_deg)
    axes = planar_rotation(rotation)
    pad = (
        Survey([geodetic(base.origin, axes @ xy) for xy in base.corners]) if rotation_deg else base
    )
    lib = build_drive(folder)
    review = defaultdict(Counter)
    lengths = defaultdict(list)
    changes = Counter()
    by_edge = defaultdict(lambda: defaultdict(Counter))
    fits = ("delivery", "capture", "exchange")
    both = defaultdict(list)
    for seed in range(count):
        center, yaw = landing_pose(base, seed, None, None)
        point = np.array([-0.9144, 0.9144])
        if corners:
            point *= [[1, 1], [-1, 1], [-1, -1], [1, -1]][seed % 4]
        old = fixture(pad, axes @ point, bearing(-point) + rotation)
        margin = pad.edge_gap(axes @ center) + ROVER_RADIUS
        group = "within_30cm_of_edge" if margin < 0.30 else "interior"

        def evaluate(h):
            return approaches(lib, pad, axes @ center, h + rotation, old)

        trials = {label: evaluate(h) for label, h in policies(center, yaw, point).items()}
        # A separate stress case models approximate knowledge at heading
        # selection. It is not an aircraft tracking error measurement.
        rng = np.random.default_rng(seed + 100000)
        observed = center + rng.uniform(-0.20, 0.20, 2)
        angle = yaw if np.linalg.norm(observed) < 0.25 else bearing(observed)
        tracking = rng.uniform(-1, 1) * math.radians(10)
        trials["inward_with_drift"] = evaluate(angle + tracking)
        axis = yaw if np.linalg.norm(observed) < 0.25 else axis_yaw(observed)
        trials["axis_with_drift"] = evaluate(axis + tracking)
        for label, data in trials.items():
            for out in (review[label], by_edge[group][label]):
                out["trials"] += 1
                for key in fits:
                    out[key] += int(data[key])
                out["supports_inside"] += int(data["supports_inside"])
                for key in fits:
                    out[key + "_supported"] += int(data[key] and data["supports_inside"])
                out["both_solo_plans"] += int(data["delivery"] and data["capture"])
            if data["capture"]:
                lengths[label].append(data["capture_polyline_m"])
        if all(trials[k]["capture"] for k in ("random", "inward", "toward_rover", "halfway")):
            for k in ("random", "inward", "toward_rover", "halfway"):
                both[k].append(trials[k]["capture_polyline_m"])
        if turns:
            rotated = [trials["random"]] + [
                evaluate(yaw + math.tau * i / turns) for i in range(1, turns)
            ]
            supported = [x for x in rotated if x["supports_inside"]]
            changes["two_supported_headings_or_more"] += int(len(supported) >= 2)
            for key in fits:
                good = sum(x[key] for x in supported)
                changes[key + "_varies_on_supported_headings"] += int(0 < good < len(supported))
                ok = sum(x[key] for x in rotated)
                changes[key + "_varies"] += int(0 < ok < turns)
                changes[key + "_all_headings"] += int(ok == turns)
                changes[key + "_no_heading"] += int(ok == 0)
    return dict(
        placements=count,
        rotations_per_placement=turns,
        cycle_corners=corners,
        pad_rotation_deg=rotation_deg,
        policies=dict(review),
        zone={name: dict(data) for name, data in by_edge.items()},
        yaw_sensitivity=dict(changes),
        mean_capture_polyline_m={k: float(np.mean(v)) for k, v in lengths.items()},
        matched_capture_count=len(both.get("random", [])),
        matched_mean_capture_polyline_m={k: float(np.mean(v)) for k, v in both.items()},
    )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--count", type=int, default=1000)
    parser.add_argument("--turns", type=int, default=8)
    parser.add_argument("--cycle-corners", action="store_true")
    parser.add_argument("--rotation-deg", type=float, default=0, help="Pad yaw in ENU")
    args = parser.parse_args()
    if not math.isfinite(args.rotation_deg):
        parser.error("Use a finite orientation")
    if args.count < 1 or args.turns < 0 or args.turns == 1:
        parser.error("Use a positive count and zero or at least two rotations")
    with TemporaryDirectory() as d:
        print(
            json.dumps(
                compare(args.count, args.turns, Path(d), args.cycle_corners, args.rotation_deg),
                indent=2,
            )
        )


if __name__ == "__main__":
    main()
