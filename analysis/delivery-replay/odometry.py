"""Fit a constant effective differential-drive model from externally measured short runs."""

import argparse
import csv
import json
import math
from pathlib import Path

import numpy as np

COLUMNS = ("use", "left_ticks", "right_ticks", "x_m", "y_m", "yaw_rad", "duration_s", "gyro_rad")


def fit(rows, ticks_per_turn):
    if not 1 <= ticks_per_turn < 1e6:
        raise ValueError("Measure ticks per output turn")
    if not rows or any(
        set(row) != set(COLUMNS) or row["use"] not in ("fit", "check") or None in row.values()
        for row in rows
    ):
        raise ValueError("Use the measurement CSV columns and mark every row fit or check")
    samples = np.array([[float(row[k]) for k in COLUMNS[1:]] for row in rows])
    left, right, x, y, turn, duration, gyro = samples.T
    if (
        not np.isfinite(samples).all()
        or np.any(duration <= 0)
        or np.any(abs(turn) >= math.pi)
        or np.any(samples[:, :2] != np.rint(samples[:, :2]))
        or np.any(abs(samples[:, :2]) >= 2**31)
    ):
        raise ValueError(
            "Use signed tick differences, positive durations and turns below 180 degrees"
        )
    angles = math.tau / ticks_per_turn
    travel = (left + right) * angles / 2
    rotation = (right - left) * angles
    train = np.array([row["use"] == "fit" for row in rows])
    straight = (abs(turn) < 0.10) & (left * right > 0)
    pivot = (abs(turn) >= 0.6) & (left * right < 0)
    for group, name in ((straight, "straight"), (pivot, "pivot")):
        if not np.any(group & ~train):
            raise ValueError(f"Hold out a separate {name} check")
        direction = travel if name == "straight" else turn
        for sign in (-1, 1):
            if not np.any(train & group & (direction * sign > 0)):
                raise ValueError(f"Need both directions for the {name} fit")
    if np.any(train & ~(straight | pivot)):
        raise ValueError("Reserve mixed arcs for checks")

    # In the initial body frame, wheel translation is along the mid-heading.
    # The displacement due to the axle offset is perpendicular to that chord.
    c, s = np.cos(turn / 2), np.sin(turn / 2)
    forward = c * x + s * y
    side = -s * x + c * y

    def slope(feature, measurement, group):
        selection = group & train
        feature = feature[selection]
        return float((feature @ measurement[selection]) / (feature @ feature))

    radius = slope(travel * np.sinc(turn / math.tau), forward, straight)
    track = slope(turn, radius * rotation, pivot)
    ahead = slope(-2 * s, side, pivot)
    if not (0 < radius < 0.1 and 0 < track < 0.5 and 0 <= ahead < 0.1):
        raise ValueError("Geometry outside pilot limits. Check units, signs and pivot location")

    predicted = radius * rotation / track
    chord = radius * travel * np.sinc(predicted / math.tau)
    dx = chord * np.cos(predicted / 2) + ahead * (1 - np.cos(predicted))
    dy = chord * np.sin(predicted / 2) - ahead * np.sin(predicted)
    errors = np.column_stack(
        (np.hypot(x - dx, y - dy), abs(turn - predicted), abs(gyro - turn) / duration)
    )
    if not np.isfinite(errors).all():
        raise ValueError("Invalid predicted motion")
    # A diagnostic against the simulated dock tolerances and bias sweep, never drive permission.
    for i, error in enumerate(errors):
        for name, value, maximum in zip(
            ("position [m]", "yaw [rad]", "gyro discrepancy [rad/s]"), error, (0.020, 0.10, 0.008)
        ):
            if value > maximum:
                raise ValueError(
                    f"Row {i + 2} {name} {value:.5f} exceeds {maximum}. Check slip, signs and scale"
                )
    return {
        "candidate": {
            "wheel_radius_m": radius,
            "track_m": track,
            "axle_ahead_m": ahead,
            "ticks_per_turn": ticks_per_turn,
        },
        "check_max_xy_m": float(errors[~train, 0].max()),
        "check_max_yaw_rad": float(errors[~train, 1].max()),
        "check_max_gyro_rad_s": float(errors[~train, 2].max()),
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("measurements", type=Path)
    parser.add_argument("--ticks-per-turn", type=float, required=True)
    args = parser.parse_args()
    try:
        with args.measurements.open(encoding="utf-8-sig", newline="") as source:
            result = fit(list(csv.DictReader(source)), args.ticks_per_turn)
    except (ValueError, OSError, csv.Error) as exc:
        parser.error(str(exc))
    print(json.dumps(result, indent=2, allow_nan=False))


if __name__ == "__main__":
    main()
