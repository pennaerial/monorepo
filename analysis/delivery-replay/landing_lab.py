# /// script
# requires-python = ">=3.11"
# dependencies = ["ziglang==0.14.1"]
# ///
"""Build a self-contained offline landing planner from the same C++ used by the rover."""

import argparse
import base64
import csv
import json
import math
import subprocess
import sys
from pathlib import Path
from tempfile import TemporaryDirectory

HERE = Path(__file__).resolve().parent
COMPONENTS = HERE.parents[1] / "payload_controller/components"
TRIALS = HERE / "data/landing-trials.json"


def samples(folder, trial, legs):
    """Retain actual 10 Hz ticks, including stops, rejected frames and pivots."""
    east, north, yaw = trial["landing_enu_deg"]
    c, s = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))
    with (folder / "trace.csv").open(newline="") as stream:
        rows = list(csv.DictReader(stream))
    result = []
    last_tick = None
    for name, leg in legs.items():
        count = round(leg["elapsed_s"] * 10)
        # A blocked pickup can be rejected before the first motor command.
        # A must still have a complete trace and a verified parked fix.
        if (
            name == "capture"
            and leg["elapsed_s"] == 0
            and leg["result"] == "hold"
            and leg.get("processed") == 0
            and legs.get("delivery", {}).get("result") == "pass"
            and last_tick is not None
        ):
            continue
        part = rows[len(result) : len(result) + count]
        if count < 1 or len(part) != count or any(row["leg"] != name for row in part):
            raise ValueError(f"Missing or reordered motion samples for {folder}")
        # A trace must show the actual handoff. Never splice in a
        # simultaneous drive, an earlier run or a moving last command.
        if last_tick is not None and (name != "capture" or int(part[0]["tick_ns"]) <= last_tick):
            raise ValueError(f"Overlapping or out-of-order rover drives in {folder}")
        if any(float(part[-1][f"{side}_rad_s"]) != 0 for side in ("left", "right")):
            raise ValueError(f"Missing final wheel stop for {name} in {folder}")
        last_tick = int(part[-1]["tick_ns"])
        for index, row in enumerate(part):
            if int(row["tick_ns"]) - int(part[0]["tick_ns"]) != index * 100_000_000:
                raise ValueError(f"Missing control tick in {folder}")
            x, y = float(row["east_m"]), float(row["north_m"])
            a, b = float(row["estimate_x"]), float(row["estimate_y"])
            # Both positions are now in the same surveyed east/north frame.
            # The zero-yaw docking station faces along the body frame's +X.
            result.append(
                [
                    round(1000 * x),
                    round(1000 * y),
                    round(math.remainder(yaw + float(row["yaw_error_deg"]), 360), 1),
                    round(1000 * (east + c * a - s * b)),
                    round(1000 * (north + s * a + c * b)),
                    row["phase"],
                    sorted(json.loads(row["tags"])),
                    row["accepted"] == "True",
                ]
            )
        target = (
            trial["target_enu_m"] if name == "delivery" else (east - 0.28 * c, north - 0.28 * s)
        )
        if abs(math.dist((x, y), target) * 1000 - leg["goal_error_mm"]) > 0.01:
            raise ValueError(f"Recorded {name} endpoint differs from the score for {folder}")
    if len(result) != len(rows):
        raise ValueError(f"Unexpected extra control ticks in {folder}")
    return result


def format_trials(trials):
    """Keep one readable JSON row for each tick instead of one line per number."""
    blocks = []
    for trial in trials:
        summary = {k: v for k, v in trial.items() if k != "samples"}
        prefix = json.dumps(summary, indent=2, allow_nan=False).removesuffix("\n}")
        rows = (json.dumps(r, separators=(",", ":"), allow_nan=False) for r in trial["samples"])
        blocks.append(prefix + ',\n  "samples": [\n    ' + ",\n    ".join(rows) + "\n  ]\n}")
    return "[\n" + ",\n".join(blocks) + "\n]\n"


def measurement(folder):
    """Keep comparable moving-camera results separate from geometric routes."""
    trial = json.loads((folder / "result.json").read_text())
    settings = {
        "tracked": True,
        "fps": 10,
        "phase_ms": 25,
        "delay_ms": 50,
        "fallback_gap_m": 0.12,
        "camera_z": 0.05,
        "camera_pitch_deg": 0,
        "camera_roll_deg": 0,
        "camera_yaw_deg": 0,
        "encoder_scale": [1, 1],
        "gyro_bias": 0,
        "rear_mu": 0.05,
        "wait_error": [0, 0, 0],
        "drop": None,
        "workload": None,
        "previous": None,
    }
    for key, expected in settings.items():
        if trial[key] != expected:
            raise ValueError(f"{folder} has a different {key}")
    mode = {"exchange": "both", "delivery": "out", "capture": "in"}[trial["run"]]
    camera = trial["camera"]
    if trial["image_size"] != {"v2": [800, 600], "v3": [800, 450]}[camera]:
        raise ValueError(f"Check image size for {folder}")
    parked = trial.get("parked_a_m")
    if parked is not None and (
        mode != "in" or len(parked) != 2 or not all(map(math.isfinite, parked))
    ):
        raise ValueError(f"Check stationary obstacle for {folder}")
    # The level, post-release fixture assumes the plane is supported.
    # Never silently treat an overhang as a normal touchdown test.
    fixture = trial.get("post_release", False) is True
    if trial["solo"] != (mode != "both" and parked is None) or (
        not fixture and trial["support_clearance_m"] < 0.035
    ):
        raise ValueError(f"Check rover count and aircraft support for {folder}")
    east, north, yaw = trial["landing_enu_deg"]
    legs = {leg["leg"]: leg for leg in trial["legs"]}
    park, dock = legs.get("delivery", {}), legs.get("capture", {})
    expected = {"in": ["capture"], "out": ["delivery"], "both": ["delivery", "capture"]}[mode]
    if mode == "both" and park.get("result") != "pass":
        expected = ["delivery"]
    if [leg["leg"] for leg in trial["legs"]] != expected:
        raise ValueError(f"Check the order of the rover drives in {folder}")
    record = dict(
        camera=camera,
        east_m=east,
        north_m=north,
        dock_deg=round((-90 - yaw) % 360, 7),
        mode=mode,
        corner=trial["corner"].upper() if mode != "out" else None,
        target_m=[round(v, 5) for v in trial["target_enu_m"]] if mode != "in" else None,
        passed=trial["passed"],
        delivery_s=park.get("elapsed_s"),
        park_mm=park.get("goal_error_mm"),
        saved_mm=park.get("saved_error_mm"),
        capture_s=dock.get("elapsed_s") or None,
        dock_mm=dock.get("goal_error_mm"),
        dock_error_deg=dock.get("yaw_error_deg"),
    )
    if parked is not None:
        record["fixedA"] = parked
    if not record["passed"]:
        stop = next(leg for leg in trial["legs"] if leg["result"] != "pass")
        record["stopped_on"] = stop["leg"]
        record["reason"] = stop["reason"]
    if record["corner"] == "POINT":
        record["corner"] = "point"
        record["peer"] = trial["waiting_enu_m"]
    # Match the field order in format_trials so a rebuild embeds identical bytes.
    record["samples"] = samples(folder, trial, legs)
    if fixture:
        record["post_release"] = True
    if park.get("result") == "pass":
        file = folder / "parked.json"
        if file.exists() or fixture or (dock and not record["capture_s"]):
            saved = json.loads(file.read_text())
            point = saved["parked_enu_m"]
            end = record["samples"][round(10 * record["delivery_s"]) - 1]
            if (
                saved["simulation_only"] is not True
                or len(point) != 2
                or not all(map(math.isfinite, point))
                or not math.isfinite(record["saved_mm"])
                # The embedded trace rounds both axes to the nearest mm.
                or abs(math.dist(end[:2], [1000 * v for v in point]) - record["saved_mm"]) > 0.72
            ):
                raise ValueError(f"Saved parking fix disagrees with the drive in {folder}")
            record["saved_enu_m"] = [round(v, 6) for v in point]
    drift = trial.get("checks", {}).get("blocked_waiter_drift_m")
    if drift is not None:
        if record["passed"] or record["capture_s"] or not 0 <= drift < math.inf:
            raise ValueError(f"Invalid blocked rover measurement in {folder}")
        record["blocked_waiter_drift_mm"] = round(1000 * drift, 1)
    return record


def flight_seconds():
    """Two separate still-air simulations. Ends at runway contact."""
    with (HERE / "data/aircraft.csv").open(encoding="utf-8", newline="") as file:
        runs = {row["id"]: row for row in csv.DictReader(file)}
    inbound, outbound = runs["run-03"], runs["run-12"]
    if (
        inbound["plan"] != "apollo-in-0.plan"
        or outbound["plan"] != "apollo-out-long-final.plan"
        or inbound["firmware"] != outbound["firmware"]
        or any(float(row["wind_kn"]) for row in (inbound, outbound))
    ):
        raise ValueError("Check Apollo timing inputs for the landing planner")
    total = sum(float(row["contact_s"]) for row in (inbound, outbound))
    if not 0 < total < math.inf:
        raise ValueError("Missing Apollo flight times")
    return round(total, 2)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--collect",
        nargs="+",
        type=Path,
        help="Refresh the compact example data from completed camera_rate.py folders",
    )
    args = parser.parse_args()
    template = (HERE / "landing-lab.template.html").read_text(encoding="utf-8")
    if template.count("__APOLLO_SECONDS__") != 1:
        raise ValueError("Expected a single placeholder for flight time")
    template = template.replace("__APOLLO_SECONDS__", str(flight_seconds()))
    if template.count("__PLANNER_WASM__") != 1:
        raise ValueError("Expected a single WebAssembly placeholder")
    if template.count("__GAZEBO_TRIALS__") != 1:
        raise ValueError("Expected a single placeholder for camera trials")
    if args.collect:
        if len({p.resolve() for p in args.collect}) != len(args.collect):
            raise ValueError("List each camera trial only once")
        trials = [measurement(p) for p in args.collect]
    else:
        trials = json.loads(TRIALS.read_text(encoding="utf-8"))
    embedded = json.dumps(trials, allow_nan=False, separators=(",", ":")).replace("<", r"\u003c")
    template = template.replace("__GAZEBO_TRIALS__", embedded)
    with TemporaryDirectory() as folder:
        binary = Path(folder) / "planner.wasm"
        subprocess.run(
            [
                sys.executable,
                "-m",
                "ziglang",
                "c++",
                "-target",
                "wasm32-wasi",
                "-mexec-model=reactor",
                "-std=c++17",
                "-Oz",
                "-fno-exceptions",
                "-fno-rtti",
                "-Wl,--strip-all",
                "-Wl,--export=work",
                "-Wl,--export=run",
                "-I",
                COMPONENTS / "payload",
                "-I",
                COMPONENTS / "util",
                HERE / "landing_lab.cpp",
                COMPONENTS / "payload/routes.cpp",
                COMPONENTS / "payload/parking.cpp",
                COMPONENTS / "payload/capture.cpp",
                "-o",
                binary,
            ],
            cwd=folder,
            check=True,
        )
        module = base64.b64encode(binary.read_bytes()).decode("ascii")
    output = HERE / "dist/landing-lab.html"
    output.parent.mkdir(exist_ok=True)
    if args.collect:
        TRIALS.write_text(format_trials(trials), encoding="utf-8", newline="\n")
    output.write_text(template.replace("__PLANNER_WASM__", module), encoding="utf-8", newline="\n")
    print(output)


if __name__ == "__main__":
    main()
