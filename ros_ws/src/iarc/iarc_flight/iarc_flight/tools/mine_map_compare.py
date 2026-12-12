"""Offline comparison of an exported survey map with read-only Gazebo truth.

Run this file directly, or use the mine_map_compare console command after a build.
Ground truth is only used here, never by perception or the flight planner.
"""

import argparse
import json
import math
import os
import subprocess
from datetime import datetime, timezone
from pathlib import Path

import numpy as np
from scipy.optimize import linear_sum_assignment


def save_json(path, payload):
    """Write a human-readable comparison artifact."""
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(payload, indent=2, allow_nan=False) + "\n")


def capture_truth(world="iarc"):
    """Read static mine model poses from the running world's scene service."""
    from google.protobuf import text_format
    from gz.msgs10.scene_pb2 import Scene

    result = subprocess.run(
        [
            "gz",
            "service",
            "-s",
            f"/world/{world}/scene/info",
            "--reqtype",
            "gz.msgs.Empty",
            "--reptype",
            "gz.msgs.Scene",
            "--timeout",
            "10000",
            "--req",
            "",
        ],
        capture_output=True,
        text=True,
        check=True,
        timeout=15,
        env={**os.environ, "GZ_IP": os.environ.get("GZ_IP", "127.0.0.1")},
    )
    scene = text_format.Parse(result.stdout, Scene())
    mines = [
        {
            "id": model.name,
            "position": [model.pose.position.x, model.pose.position.y, model.pose.position.z],
        }
        for model in scene.model
        if model.name.startswith("iarc_mine_")
    ]
    if not mines:
        raise ValueError("No IARC mines found in the scene; check the world and generation status")
    return {
        "frame": "world_enu",
        "world": world,
        "captured_at": datetime.now(timezone.utc).isoformat(),
        "source": f"/world/{world}/scene/info",
        "mines": mines,
    }


def coordinates(payload, frame):
    """Validate mine coordinates and convert local NED observations to world ENU."""
    if payload.get("frame") != frame:
        raise ValueError(f"Expected {frame} coordinates, got {payload.get('frame')!r}")
    points = np.asarray([mine["position"] for mine in payload["mines"]], dtype=float)
    if not len(points):
        points = np.empty((0, 3))
    if points.shape != (len(payload["mines"]), 3) or not np.all(np.isfinite(points)):
        raise ValueError("Mine positions must be finite three-dimensional coordinates")
    ids = [str(mine["id"]) for mine in payload["mines"]]
    if len(set(ids)) != len(ids):
        raise ValueError("Mine IDs must be unique within each map")
    if frame == "local_ned":
        origin = np.asarray(payload["world_origin_enu"], dtype=float)
        if origin.shape != (3,) or not np.all(np.isfinite(origin)):
            raise ValueError("world_origin_enu must contain three finite coordinates")
        points = points[:, [1, 0, 2]] * [1, 1, -1] + origin
    return points


def compare_maps(detected, truth, radius=0.2):
    """Maximize one-to-one matches within a horizontal radius, then minimize error.

    Dummy assignments allow unmatched estimates. A duplicate estimate cannot
    count as another true positive for an already matched ground-truth mine.
    No translation, rotation or fitted registration is applied to hide errors.
    """
    if not math.isfinite(radius) or radius <= 0:
        raise ValueError("Matching radius must be finite and positive")
    estimates = coordinates(detected, "local_ned")
    actual = coordinates(truth, "world_enu")
    matches = []
    if len(estimates) and len(actual):
        distances = np.linalg.norm(estimates[:, None, :2] - actual[None, :, :2], axis=2)
        penalty = (len(estimates) + 1) * radius
        costs = np.full((len(estimates), len(actual) + len(estimates)), penalty)
        costs[:, : len(actual)] = np.where(distances <= radius, distances, 2 * penalty)
        rows, columns = linear_sum_assignment(costs)
        matches = [
            {
                "detection_index": int(i),
                "truth_index": int(j),
                "detection_id": detected["mines"][i]["id"],
                "truth_id": truth["mines"][j]["id"],
                "error_m": float(distances[i, j]),
            }
            for i, j in zip(rows, columns)
            if j < len(actual) and distances[i, j] <= radius
        ]
    matched_estimates = {m["detection_index"] for m in matches}
    matched_truth = {m["truth_index"] for m in matches}
    unmatched = [i for i in range(len(estimates)) if i not in matched_estimates]
    missed = [i for i in range(len(actual)) if i not in matched_truth]
    errors = np.array([m["error_m"] for m in matches])
    tp, fp, fn = len(matches), len(unmatched), len(missed)
    return {
        "search_complete": detected.get("search_complete"),
        "reason": detected.get("reason"),
        "matching_radius_m": radius,
        "truth_count": len(actual),
        "estimate_count": len(estimates),
        "matched_count": tp,
        "extra_estimates": fp,
        "missed_count": fn,
        "precision": tp / (tp + fp) if tp + fp else None,
        "recall": tp / (tp + fn) if tp + fn else None,
        "f1": 2 * tp / (2 * tp + fp + fn) if 2 * tp + fp + fn else None,
        "matched_rmse_m": float(np.sqrt(np.mean(errors**2))) if tp else None,
        "matched_median_error_m": float(np.median(errors)) if tp else None,
        "matched_max_error_m": float(np.max(errors)) if tp else None,
        "matches": matches,
        "unmatched_detection_indices": unmatched,
        "missed_truth_indices": missed,
    }


def plot_comparison(detected, truth, report, path):
    """Save a field overlay and error distribution using an offline renderer."""
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    estimates = coordinates(detected, "local_ned")
    actual = coordinates(truth, "world_enu")
    fig, (ax, errors_ax) = plt.subplots(
        1, 2, figsize=(12, 12), gridspec_kw={"width_ratios": [1.2, 1]}
    )
    ax.scatter(
        actual[:, 0],
        actual[:, 1],
        s=32,
        facecolors="none",
        edgecolors="#16804a",
        label=f"Actual mines ({len(actual)})",
        zorder=3,
    )
    ax.scatter(
        estimates[:, 0],
        estimates[:, 1],
        s=12,
        c="#2364c6",
        alpha=0.6,
        label=f"Map estimates ({len(estimates)})",
        zorder=2,
    )
    missed = report["missed_truth_indices"]
    extra = report["unmatched_detection_indices"]
    ax.scatter(
        actual[missed, 0],
        actual[missed, 1],
        s=52,
        c="#b31e32",
        marker="x",
        label=f"Missed actual mines ({len(missed)})",
        zorder=4,
    )
    ax.scatter(
        estimates[extra, 0],
        estimates[extra, 1],
        s=14,
        c="#e58a21",
        marker="x",
        alpha=0.6,
        label=f"Extra estimates ({len(extra)})",
        zorder=2,
    )
    for match in report["matches"]:
        a, b = actual[match["truth_index"]], estimates[match["detection_index"]]
        ax.plot([a[0], b[0]], [a[1], b[1]], color="#2364c6", lw=0.5, alpha=0.5)
    ax.set(xlabel="World east (m)", ylabel="World north (m)", title="Mine positions in Gazebo ENU")
    ax.set_aspect("equal", adjustable="box")
    ax.grid(alpha=0.2)
    ax.legend(loc="upper center", bbox_to_anchor=(0.5, -0.07), fontsize=8)
    errors = [m["error_m"] for m in report["matches"]]
    errors_ax.hist(errors, bins=20, color="#2364c6", alpha=0.8)
    errors_ax.set(
        xlabel="Horizontal position error (m)",
        ylabel="Matched mine pairs",
        title="Error for one-to-one matches",
    )
    errors_ax.set_xlim(0, report["matching_radius_m"])
    errors_ax.grid(axis="y", alpha=0.2)

    def percent(value):
        return "n/a" if value is None else f"{value:.1%}"

    median = report["matched_median_error_m"]
    error_summary = f"Median matched error: {median:.3f} m" if median is not None else "No matches"
    summary = (
        f"Survey complete: {report['search_complete']}\n"
        f"Matching radius: {report['matching_radius_m']:.2f} m\n"
        f"Matched: {report['matched_count']} / {len(actual)} actual mines\n"
        f"Extra estimates: {len(extra)}    Missed mines: {len(missed)}\n"
        f"Precision: {percent(report['precision'])}    Recall: {percent(report['recall'])}\n"
        f"{error_summary}"
    )
    errors_ax.text(0, -0.13, summary, transform=errors_ax.transAxes, va="top", fontsize=11)
    errors_ax.text(
        0,
        -0.37,
        "Extra estimates include duplicates and positions outside the matching radius.\n"
        "Errors describe matched pairs only. No fitted alignment is applied.",
        transform=errors_ax.transAxes,
        va="top",
        fontsize=9,
        color="#555555",
    )
    fig.suptitle("IARC survey map compared with simulator ground truth", fontsize=15)
    fig.tight_layout(rect=(0, 0.16, 1, 0.97))
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(path, dpi=180, bbox_inches="tight")
    plt.close(fig)


def main(argv=None):
    """Capture the active layout or compare two saved map files; no flight commands."""
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest="command", required=True)
    capture = sub.add_parser(
        "capture", help="Read current Gazebo mine poses without changing the sim"
    )
    capture.add_argument("--world", default="iarc")
    capture.add_argument("--output", type=Path, default=Path("/tmp/iarc/ground_truth.json"))
    compare = sub.add_parser("compare", help="Create a JSON report and PNG overlay from saved maps")
    compare.add_argument("detected", type=Path)
    compare.add_argument("truth", type=Path)
    compare.add_argument("--radius", type=float, default=0.2)
    compare.add_argument("--output-dir", type=Path, default=Path("/tmp/iarc/comparison"))
    args = parser.parse_args(argv)
    try:
        if args.command == "capture":
            truth = capture_truth(args.world)
            save_json(args.output, truth)
            print(f"Captured {len(truth['mines'])} actual mines: {args.output}")
        else:
            detected = json.loads(args.detected.read_text())
            truth = json.loads(args.truth.read_text())
            report = compare_maps(detected, truth, args.radius)
            report["detected_map"] = str(args.detected.resolve())
            report["truth_map"] = str(args.truth.resolve())
            save_json(args.output_dir / "detected_map.json", detected)
            save_json(args.output_dir / "ground_truth.json", truth)
            save_json(args.output_dir / "comparison.json", report)
            plot_comparison(detected, truth, report, args.output_dir / "comparison.png")
            print(
                json.dumps(
                    {
                        k: v
                        for k, v in report.items()
                        if k
                        not in ("matches", "unmatched_detection_indices", "missed_truth_indices")
                    },
                    indent=2,
                )
            )
            print(f"Overlay: {args.output_dir / 'comparison.png'}")
    except (OSError, ValueError, KeyError, subprocess.SubprocessError) as exc:
        parser.exit(1, f"Comparison failed: {exc}\n")


if __name__ == "__main__":
    main()
