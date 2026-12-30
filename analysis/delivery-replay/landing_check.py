# /// script
# requires-python = ">=3.11"
# dependencies = ["geographiclib", "numpy", "opencv-python-headless", "pupil-apriltags", "pyyaml"]
# ///
"""Test rendered deliveries, sweep landing geometries or summarize projected exchanges."""

import argparse
import csv
import json
import math
from collections import Counter
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace

import cv2
import numpy as np
from autopark import RELEASE, Calibration, build_drive, example_survey, planar_rotation, prepare
from exchange import fixture
from projected import Lens, PrintCamera, lab_landings, motion

# isort: split
from payload.dlz import EDGE_RESERVE, HALF_PLANE, ROVER_RADIUS, SIDE_M
from payload.permission import inside_pad


def check_short_motion(pilot, lens, seed, center, yaw):
    """Drive one solo plan with noisy projected corners and a perturbed start."""
    rng = np.random.default_rng(seed)
    xy = pilot.xy.copy() + rng.uniform(-0.008, 0.008, 2)
    heading = math.remainder(pilot.yaw + rng.uniform(-0.025, 0.025), math.tau)
    model = SimpleNamespace(
        plant_geometry=pilot.calibration.geometry, fps=10, delay_ms=50, noise=True
    )
    rotation = planar_rotation(yaw)
    result, _, _, now, _, _ = motion(
        pilot, lens, xy, heading, center, yaw, None, rng, model, lambda p: center + rotation @ p
    )
    if result in {"unsafe clearance", "false completion"}:
        raise RuntimeError(f"Landing {seed} failed the ground-truth check: {result}")
    if result == "ready" and not pilot.returning:
        pilot.record(now)
    return result


def approach_map(center, yaw, waiting, *, edge, wing, straight):
    """Independent grid check of a return corridor, before a delivery blocks it.

    Flood the allowed center positions with no steering or visibility constraints.
    This is a diagnostic for the square sweep only. A connection is worth
    investigating. It cannot authorize a route or prove that none exists.
    """
    rotation = planar_rotation(yaw)
    start = (waiting - center) @ rotation
    nearest = np.clip(start, -HALF_PLANE, HALF_PLANE)
    distance = math.dist(start, nearest)
    if distance < ROVER_RADIUS + min(wing, 0.080):
        return "waiting clearance"

    # Allow an initial outward move from inside the planning cushion.
    # Include an extra 1.5 pixels so raster rounding cannot erase this start.
    # Resolve small gaps between the staging point and the inflated
    # front edge even when the plane lands at an angle.
    pixel = 0.0003 if straight < 0.05 else 0.0007
    radius = ROVER_RADIUS + wing
    if distance < radius + 1.5 * pixel:
        exit_point = nearest + (start - nearest) * ((radius + 1.5 * pixel) / distance)
        waiting = center + rotation @ exit_point

    half = SIDE_M / 2 - ROVER_RADIUS - edge
    staging = center + rotation @ (RELEASE[:2] - np.array([straight, 0.0]))
    if max(abs(staging)) > half:
        return "staging outside inset"
    if max(abs(waiting)) > half:
        return "waiting outside inset"

    cells = round(2 * half / pixel)

    def index(p):
        return np.rint((p + half) * (cells / (2 * half))).astype(np.int32)

    # Round the four corners of the inflated airframe, independently of
    # the segment tests in routes.cpp. Adjacent cells share an edge.
    angles = np.arange(256) * math.tau / 256
    rays = np.column_stack((np.cos(angles), np.sin(angles)))
    outline = np.sign(rays) * HALF_PLANE + rays * radius
    grid = np.zeros((cells + 1, cells + 1), dtype=np.uint8)
    cv2.fillConvexPoly(grid, index(center + outline @ rotation.T), 1)
    x, y = index(waiting)
    u, v = index(staging)
    if grid[y, x] or grid[v, u]:
        return "endpoint in inflated aircraft"
    cv2.floodFill(grid, None, (int(x), int(y)), 2, flags=4)
    return "connected" if grid[v, u] == 2 else "blocked by aircraft"


def sweep(
    library, count, short_motion, probe=None, audit_holds=False, *, all_motion=False, start=0
):
    """Repeatable supported landings, with the waiting rover cycling through four corners."""
    pad = example_survey()
    calibration = Calibration(standard_lens=True)
    counts = {mode: Counter() for mode in ("delivery", "capture", "exchange")}
    reverse_holds = Counter()
    approach_holds = Counter()
    openings = []
    lenses = {name: Lens(name, 800) for name in ("v2", "v3")} if short_motion or all_motion else {}
    driven = Counter()
    for i, center, yaw, sign in lab_landings(count, start):
        waiting = fixture(pad, np.array(sign) * 0.9144, math.atan2(-sign[1], -sign[0]))

        def plan(rover, *, peer=None, parked=None):
            return prepare(
                library,
                pad,
                center,
                yaw,
                payload_id=rover,
                peer=peer,
                parked=parked,
                calibration=calibration,
            )

        expected = []
        for mode, totals in counts.items():
            outbound = inbound = None
            try:
                if mode == "capture":
                    pilot = inbound = plan(1, parked=waiting)
                    short = math.dist(pilot.route[-1], pilot.dock[:2]) < 0.15
                else:
                    pilot = outbound = plan(0, peer=waiting if mode == "exchange" else None)
                    short = mode == "delivery" and pilot.reverse_switch > -0.38
                    east, north = pilot.landing.enu(pilot.target)
                    if mode == "exchange":
                        # As in the browser, assume delivery stopped exactly on target.
                        parked = fixture(pad, np.array([east, north]), 0)
                        parked["payload_id"] = 0
                        try:
                            inbound = plan(1, parked=waiting, peer=parked)
                        except ValueError:
                            totals["A only"] += 1
                            raise
                    if math.isclose(abs(east), abs(north), abs_tol=1e-5):
                        totals["corner"] += 1
            except ValueError as exc:
                totals[str(exc)] += 1
                if mode == "delivery" and str(exc) == "No clear initial reverse corridor":
                    # Only the physical boundary is hard. Distinguish the
                    # initial footprint from a reverse that cannot fit.
                    clearance = pad.edge_gap(center + planar_rotation(yaw) @ RELEASE[:2])
                    if clearance < 0:
                        reverse_holds["overhang at dock"] += 1
                    else:
                        reverse_holds["first reverse"] += 1
                if (
                    audit_holds
                    and mode == "exchange"
                    and str(exc) == "No clear approach to the payload side of the spar"
                ):
                    position = np.array(sign) * 0.9144
                    # Repeat the same diagnostic at each planning allowance.
                    for edge, wing, straight in [
                        (0.155, 0.100, 0.075),
                        (0.145, 0.095, 0.061),
                        (0.145, 0.080, 0.0455),
                        (0.145, 0.075, 0.0405),
                        (0.012, 0.050, 0.031),
                        (0.0, 0.040, 0.022),
                        (0.0, 0.035, 0.014),
                    ]:
                        result = approach_map(
                            center, yaw, position, edge=edge, wing=wing, straight=straight
                        )
                        approach_holds[straight, result] += 1
                        if result == "connected":
                            openings.append((i, straight))
                expected.append(0)
                continue
            expected.append(1)
            totals["planned"] += 1
            # Count only intermediate waypoints. The initial reverse and
            # the final dock are separate actions even on a straight path.
            if outbound is not None and len(outbound.route) > 1:
                totals["delivery detour"] += 1
            if inbound is not None and len(inbound.route) > 1:
                totals["capture detour"] += 1
            close = mode == "delivery" and pilot.park_gap_m < 0.35
            # A long approach can still squeeze past a fin. Test it
            # separately from the two-rover runs in projected.py.
            if close or short or (all_motion and mode != "exchange"):
                for name, lens in lenses.items():
                    run = plan(1, parked=waiting) if mode == "capture" else plan(0)
                    result = check_short_motion(run, lens, i, center, yaw)
                    category = "close parking" if close else mode
                    if not short and not close:
                        category = "regular " + mode
                    driven[category, name, result] += 1
                    if result != "ready":
                        # Print the same bearing and waiting corner as the offline map.
                        corner = ("N" if sign[1] > 0 else "S") + ("E" if sign[0] > 0 else "W")
                        dock = (-90 - math.degrees(yaw)) % 360
                        print(
                            f"Motion hold {i} {mode} {name} at east {center[0]:.6f} m, "
                            f"north {center[1]:.6f} m, dock {dock:.6f} deg, "
                            f"waiting {corner if mode == 'capture' else 'none'} - {result}"
                        )
        if probe:
            # Feed the same cases and expected decisions to a second
            # architecture without depending on numpy in the guest.
            rotation = planar_rotation(yaw)
            local = (pad.corners - center) @ rotation
            start = (np.array(sign) * 0.9144 - center) @ rotation
            heading = math.remainder(math.atan2(-sign[1], -sign[0]) - yaw, math.tau)
            print(i, *local.ravel(), *start, heading, *expected, file=probe)
    for mode, totals in counts.items():
        print(mode, count, "placements", dict(totals))
    if reverse_holds:
        print("Delivery reverse holds", dict(reverse_holds))
    for (straight, result), amount in sorted(approach_holds.items()):
        print("Exchange approach holds", straight, result, amount)
    if openings:
        print("Check connected holds (placement, straight [m])", openings[:20])
    for key, amount in sorted(driven.items()):
        print(*key, amount)


def check(library, args, camera):
    pad = example_survey()
    center = np.array([args.east, args.north])
    yaw = math.radians(-90 - args.dock)
    rotation = planar_rotation(yaw)
    peer = obstacle = None
    if args.waiting or args.waiting_enu is not None:
        if args.waiting_enu is not None:
            xy = np.asarray(args.waiting_enu)
        else:
            east = 1 if "E" in args.waiting else -1
            north = 1 if "N" in args.waiting else -1
            xy = np.array([east, north]) * 0.9144
        peer = fixture(pad, xy, math.atan2(-xy[1], -xy[0]))
        # Only the independent scorer sees the actual waiting position.
        actual = xy if args.waiting_actual is None else np.asarray(args.waiting_actual)
        obstacle = rotation.T @ (actual - center)
    lens = PrintCamera(camera)
    calibration = Calibration(standard_lens=True)
    errors, saved, outcomes = [], [], Counter()
    for seed in range(args.runs):
        rng = np.random.default_rng(seed)
        model = SimpleNamespace(
            plant_geometry=calibration.geometry, fps=10, delay_ms=50, noise=seed > 0
        )
        try:
            pilot = prepare(library, pad, center, yaw, peer=peer, calibration=calibration)
            inside_pad(pilot.landing, 0.035)
            if seed == 0:
                print(camera, "target [east, north] in m", pilot.landing.enu(pilot.target).round(4))
            xy = pilot.dock[:2].copy()
            angle = pilot.dock[2]
            if model.noise:
                xy += rng.uniform(-0.008, 0.008, 2)
                angle += rng.uniform(-0.025, 0.025)
            result, actual, _, now, _, _ = motion(
                pilot,
                lens,
                xy,
                angle,
                center,
                yaw,
                obstacle,
                rng,
                model,
                lambda p: center + rotation @ p,
            )
            if result == "ready":
                record = pilot.record(now)
                saved.append(
                    1000 * math.dist(pad.capture_position(record), center + rotation @ actual)
                )
                errors.append(1000 * math.dist(actual, pilot.target))
        except ValueError as exc:
            result = str(exc)
        outcomes[result] += 1
        if seed == 0 or result != "ready":
            print(camera, "seed", seed, result)
    print(camera, dict(outcomes))
    if errors:
        for name, values in (("parking", errors), ("saved position", saved)):
            print(
                name, "median / maximum error [mm]", np.round([np.median(values), max(values)], 1)
            )
    return outcomes["ready"] == args.runs


def audit_return(row, settings):
    """Diagnose a stopped return on the actual pad, with the newly parked rover removed."""
    center = np.array([float(row["x_m"]), float(row["y_m"])])
    yaw = math.radians(float(row["yaw_deg"]))
    if settings["chain"]:
        # A true first landing supplies B's physical stop, even if its saved fix drifted.
        waiting = np.array([float(row["prior_east_m"]), float(row["prior_north_m"])])
    else:
        # For a fixture, test the requested corner. The drive also perturbs this
        # start by up to 25 mm on each aircraft axis in noisy runs.
        corner = row["corner"]
        if corner not in {"nw", "ne", "se", "sw"}:
            raise ValueError("Missing waiting corner")
        signs = np.array([1 if side in corner else -1 for side in "en"])
        waiting = signs * (SIDE_M / 2 - settings["waiting_inset"])
    if not np.isfinite([*center, *waiting, yaw]).all():
        raise ValueError("Invalid simulated pose")
    # Compare a preferred lane with the narrowest edge route. This
    # diagnostic omits A, axle swing and visibility. It cannot permit motion.
    return tuple(
        approach_map(center, yaw, waiting, edge=edge, wing=wing, straight=straight)
        for edge, wing, straight in ((EDGE_RESERVE + 0.025, 0.065, 0.0405), (0.0, 0.035, 0.014))
    )


def summarize(folders, *, audit_holds=False):
    """Check completed projected.py outputs before combining their measurements."""
    rows = []
    corridors = Counter()
    if len({folder.resolve() for folder in folders}) != len(folders):
        raise ValueError("Each trial folder must occur once")
    for folder in folders:
        summary = json.loads((folder / "result.json").read_text())
        with (folder / "cases.csv").open(newline="") as stream:
            cases = list(csv.DictReader(stream))
        results = Counter(f"{row['stage']} - {row['result']}" for row in cases)
        if not cases or results != summary["results"]:
            raise ValueError(f"Missing or inconsistent measurements in {folder}")
        if audit_holds:
            for row in cases:
                if row["stage"] in {"capture", "handoff"} and row["result"] != "ready":
                    corridors[audit_return(row, summary["settings"])] += 1
        rows.extend(cases)

    stopped = Counter((r["stage"], r["result"]) for r in rows if r["result"] != "ready")
    started = [r for r in rows if r["stage"] not in ("plan", "prior")]
    ready = [r for r in started if r["stage"] == "capture" and r["result"] == "ready"]
    corners = [
        r
        for r in ready
        if abs(abs(float(r["target_east_m"])) - abs(float(r["target_north_m"]))) < 0.00011
    ]
    print(f"{len(rows)} cases, {len(started)} exchanges started, {len(ready)} completed")
    print(f"{len(corners)} corner targets among completed exchanges")
    # A direct leg contains just the parking or staging point. The
    # initial reverse and final spar alignment are separate maneuvers.
    if ready and all(r.get("delivery_waypoints") and r.get("capture_waypoints") for r in ready):
        outbound = np.array([int(r["delivery_waypoints"]) for r in ready])
        inbound = np.array([int(r["capture_waypoints"]) for r in ready])
        if min(outbound.min(), inbound.min()) < 1:
            raise ValueError("Missing route on a completed exchange")
        print(
            "Completed with an initial A* detour, delivery / capture / either",
            (outbound > 1).sum(),
            (inbound > 1).sum(),
            ((outbound > 1) | (inbound > 1)).sum(),
        )
    if audit_holds:
        print("Stopped returns on the true pad without A, preferred / tight passage")
        for (preferred, narrow), count in corridors.most_common():
            print(f"{count} returns, {preferred} / {narrow}")
    for (stage, reason), count in stopped.most_common():
        print(stage, count, reason)
    for column in ("prior_margin_m", "margin_m"):
        values = [float(r[column]) for r in rows if r.get(column)]
        if values:
            print(column, "minimum", min(values))
    if ready:
        print("Completed exchanges, median / P95 / maximum")
        for metric in (
            "drive_s",
            "return_s",
            "both_s",
            "park_mm",
            "record_mm",
            "dock_mm",
            "heading_error_deg",
        ):
            values = [
                float(r["drive_s"]) + float(r["return_s"])
                if metric == "both_s"
                else abs(float(r[metric]))
                for r in ready
            ]
            if not np.isfinite(values).all():
                raise ValueError(f"Invalid measurement for {metric}")
            print(metric, np.percentile(values, [50, 95, 100]).round(2))
        # Older CSVs lack ground-truth stop coordinates. Never substitute
        # a command or a saved estimate for the physically achieved stop.
        if all(r.get("pad_target_mm") for r in ready):
            errors = [float(r["pad_target_mm"]) for r in ready]
            if not np.isfinite(errors).all():
                raise ValueError("Invalid pad target error")
            print("pad_target_mm", np.percentile(errors, [50, 95, 100]).round(2))
            if corners:
                offsets = [
                    (SIDE_M / 2 - abs(float(row[key]))) * 1000
                    for row in corners
                    for key in ("stop_east_m", "stop_north_m")
                ]
                if not np.isfinite(offsets).all():
                    raise ValueError("Invalid corner stop")
                print(
                    "Corner center insets [mm], P5 / median / P95",
                    np.percentile(offsets, [5, 50, 95]).round(1),
                )
    if any(reason in {"unsafe clearance", "false completion"} for _, reason in stopped):
        raise SystemExit(1)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--east", type=float, default=0.692, help="Aircraft east offset [m]")
    parser.add_argument("--north", type=float, default=-0.965, help="Aircraft north offset [m]")
    parser.add_argument(
        "--dock", type=float, default=356.667, help="Dock bearing clockwise from north [deg]"
    )
    waiting = parser.add_mutually_exclusive_group()
    waiting.add_argument("--waiting", choices=["NW", "NE", "SE", "SW"])
    waiting.add_argument(
        "--waiting-enu",
        type=float,
        nargs=2,
        metavar=("EAST_M", "NORTH_M"),
        help="Saved rover center in the local survey frame",
    )
    parser.add_argument(
        "--waiting-actual",
        type=float,
        nargs=2,
        metavar=("EAST_M", "NORTH_M"),
        help="Actual rover center, used only to score clearance during the delivery",
    )
    parser.add_argument(
        "--runs", type=int, default=16, help="Runs per lens, including one clean run"
    )
    parser.add_argument(
        "--sweep", type=int, help="Test this many supported landings, geometry only"
    )
    parser.add_argument(
        "--sweep-start", type=int, default=0, help="First placement index for a repeatable sweep"
    )
    motion_options = parser.add_mutually_exclusive_group()
    motion_options.add_argument(
        "--all-motion",
        action="store_true",
        help="Drive every feasible single-rover plan in the sweep with both lenses",
    )
    motion_options.add_argument(
        "--short-motion",
        action="store_true",
        help="Drive the early turns and short single-rover captures in the sweep using projected corners",
    )
    parser.add_argument(
        "--probe-input", type=Path, help="Write sweep inputs for the native ARM probe"
    )
    parser.add_argument(
        "--summarize", nargs="+", type=Path, help="Combine finished projected.py trial folders"
    )
    parser.add_argument(
        "--audit-holds", action="store_true", help="Check blocked approaches on an independent grid"
    )
    args = parser.parse_args()
    if args.audit_holds and args.sweep is None and not args.summarize:
        parser.error("--audit-holds requires --sweep or --summarize")
    if args.waiting_actual and not (args.waiting or args.waiting_enu):
        parser.error("--waiting-actual requires --waiting or --waiting-enu")
    if (args.waiting or args.waiting_enu) and (args.sweep is not None or args.summarize):
        parser.error("Specify a waiting position only for an individual landing")
    if not all(
        map(
            math.isfinite,
            [
                args.east,
                args.north,
                args.dock,
                *(args.waiting_enu or ()),
                *(args.waiting_actual or ()),
            ],
        )
    ):
        parser.error("Use finite landing and waiting positions and a finite heading")
    if args.sweep_start < 0 or ((args.all_motion or args.sweep_start) and args.sweep is None):
        parser.error("--all-motion and nonnegative --sweep-start require --sweep")
    if args.summarize:
        if args.sweep is not None or args.short_motion or args.probe_input:
            parser.error("--summarize reads finished exchanges separately from geometry sweeps")
        summarize(args.summarize, audit_holds=args.audit_holds)
        return
    if (args.short_motion or args.probe_input) and args.sweep is None:
        parser.error("--short-motion and --probe-input require --sweep")
    if args.runs < 1 or (args.sweep is not None and args.sweep < 1):
        parser.error("Provide a positive number of runs")
    cv2.setNumThreads(1)
    with TemporaryDirectory() as folder:
        library = build_drive(Path(folder))
        if args.sweep:
            options = dict(
                audit_holds=args.audit_holds, all_motion=args.all_motion, start=args.sweep_start
            )
            if args.probe_input:
                with args.probe_input.open("x", encoding="ascii") as probe:
                    sweep(library, args.sweep, args.short_motion, probe, **options)
            else:
                sweep(library, args.sweep, args.short_motion, **options)
            return 0
        results = [check(library, args, camera) for camera in ("v2", "v3")]
    return 0 if all(results) else 1


if __name__ == "__main__":
    raise SystemExit(main())
