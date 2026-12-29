"""Forward standard-lens delivery on the companion, using the portable planner's target."""

import math

import numpy as np

from payload.delivery import FINS, FRONT, SPAR, vector
from payload.dlz import EDGE_RESERVE, SPAR_OFFSET, airframe_gap, direction

STOP = (0.0, 0.0)


def wrap(angle):
    return math.remainder(angle, math.tau)


def distance_to_path(point, path):
    starts = np.asarray(path[:-1])
    segments = np.diff(path, axis=0)
    fractions = ((point - starts) * segments).sum(axis=1) / np.maximum(
        (segments**2).sum(axis=1), 1e-10
    )
    nearest = starts + np.clip(fractions, 0, 1)[:, None] * segments
    return float(np.linalg.norm(point - nearest, axis=1).min())


def alternate_perimeter(pilot, corners, approach):
    """Try the explicitly calibrated parking setback only after the preferred plan fails."""
    limit = pilot.calibration.fallback_gap_m
    edges = np.roll(corners, -1, axis=0) - corners
    units = edges / np.linalg.norm(edges, axis=1)[:, None]
    pivot = pilot.dock[:2] - direction(pilot.dock[2]) * 0.115
    # Preserve a foot of inset at each corner. Extend at most 0.4 m along an edge.
    # Offsetting the actual surveyed lines avoids assuming a perfect square.
    candidates = []
    for inset in (0.315, 0.29):
        previous = np.roll(units, 1, axis=0)
        inward = units - previous
        corners_in = (
            corners
            + inward
            * (inset / np.abs(units[:, 0] * previous[:, 1] - units[:, 1] * previous[:, 0]))[:, None]
        )
        for i, p in enumerate(corners_in):
            for along in (units[i], -previous[i]):
                for d in range(11):
                    goal = p + 0.04 * d * along
                    gap = airframe_gap(goal)
                    if (
                        np.linalg.norm(goal) > pilot.calibration.vision_range_m
                        or goal[0] > -0.72
                        or abs(goal[1]) > -1.12 * goal[0]
                        or gap < limit + 0.03
                        or pilot.landing.edge_gap(goal) < EDGE_RESERVE + 0.06
                    ):
                        continue
                    if pilot.peer is not None and (
                        math.dist(goal, pilot.peer) < 0.48
                        or distance_to_path(pilot.peer, [pivot, goal]) < 0.35
                    ):
                        continue
                    candidates.append((d, -gap, goal))
    for _, _, goal in sorted(candidates, key=lambda item: item[:2]):
        if pilot.peer is not None:
            route = approach(goal)
            if (
                route is None
                or distance_to_path(goal, [pilot.peer, *route, pilot.dock[:2]]) < 0.395
            ):
                continue
        return goal
    raise ValueError("No perimeter target with a clear exchange route")


class TrackedDelivery:
    """Use tag 21 to start, track a visible wing during turns and insist on a pair to park."""

    def __init__(self):
        self.previous = None
        self.command = STOP
        self.distance = self.disagreement = self.missing_m = 0.0
        self.stall_since = self.park_since = self.last_fix = self.started = None
        self.first_fix = False
        self.last_pair = None
        self.stationary = False
        self.last_seen_stamp = 0

    @staticmethod
    def clear(pilot, xy, edge_margin=0.025):
        return (
            pilot.landing.edge_gap(xy) >= EDGE_RESERVE + edge_margin
            and airframe_gap(xy) >= 0.006
            and (pilot.peer is None or math.dist(pilot.peer, xy) >= 0.27)
        )

    def predict(self, pilot, now, counts, gyro):
        radius, track, axle, ticks = pilot.calibration.geometry
        if not math.isfinite(now) or now <= 0 or not abs(gyro) <= 3:
            raise ValueError("Invalid clock or gyro")
        previous, self.previous = self.previous, (now, tuple(int(x) for x in counts))
        if previous is None:
            self.started = now
            self.dt = 0.1
            return
        self.dt = now - previous[0]
        if not 0 < self.dt <= 0.22 or now - self.started > 45:
            raise ValueError("Feedback or parking deadline missed")
        wheel = np.array(
            [
                ((int(x) - y + 2**31) % 2**32 - 2**31) * math.tau / ticks
                for x, y in zip(counts, previous[1])
            ]
        )
        peak = max(abs(wheel))
        if not peak <= 13 * self.dt + 0.1:
            raise ValueError("Implausible track speed")
        if any(
            abs(request) > 1.4 and request * motion <= 0
            for request, motion in zip(self.command, wheel)
        ):
            if self.stall_since is None:
                self.stall_since = now
            elif now - self.stall_since > 0.9:
                raise ValueError("Track stopped or encoder direction reversed")
        else:
            self.stall_since = None
        turn = gyro * self.dt
        self.disagreement = (
            self.disagreement * (1 - self.dt) + (wheel[1] - wheel[0]) * radius / track - turn
        )
        if not abs(self.disagreement) <= 0.24:
            raise ValueError("Encoder and gyro turn disagree")
        ds = wheel.mean() * radius
        self.distance += abs(ds)
        self.missing_m += abs(ds)
        self.stationary = peak < 0.35 * self.dt and abs(gyro) < 0.06
        pilot.xy = (
            pilot.xy
            + direction(pilot.yaw + turn / 2) * ds
            + (direction(pilot.yaw) - direction(pilot.yaw + turn)) * axle
        )
        pilot.yaw = wrap(pilot.yaw + turn)

    def correct(self, pilot, now, plane, vision, age):
        if vision is None:
            return None
        stamp, base, yaw, ids = vision
        seen = set(ids)
        observed = vector(base, 3)[:2] + SPAR_OFFSET
        pair = len(ids) >= 2
        error = observed - pilot.xy
        angle = wrap(yaw - pilot.yaw)
        if (
            not 0 <= age <= 0.15
            or stamp <= self.last_seen_stamp
            or not ids
            or len(ids) != len(seen)
            or FRONT.isdisjoint(seen)
            or not seen <= (FRONT | FINS)
            or FINS <= seen
            or not abs(yaw) <= math.pi
            or observed[0] >= -0.24
            or not np.linalg.norm(error) < (0.10 if pair else 0.065)
            or not abs(angle) < (0.22 if pair else 0.15)
            or not self.first_fix
            and SPAR not in seen
            or not pair
            and SPAR not in seen
            and pilot.phase == "reverse"
        ):
            pilot.rejection = "Rejected stale or inconsistent track observation"
            return None
        if not self.clear(pilot, observed, 0.01):
            raise ValueError("Visual position crosses a clearance margin")
        self.first_fix = True
        self.last_seen_stamp = stamp
        self.last_fix = now - age
        self.missing_m = 0.0
        # A single tag constrains drift during the turn. It never creates a saved coordinate.
        pilot.xy += error * (0.40 if pair else 0.14)
        pilot.yaw = wrap(pilot.yaw + angle * (0.35 if pair else 0.08))
        if pair:
            self.last_pair = now - age
            pilot.fix = pilot.delivery.observe(stamp, now, plane, base, ids)
            return observed
        pilot.fix = plane.coordinates(pilot.delivery.lever + pilot.delivery.map_to_frd @ base)
        return None

    def drive(self, pilot, speed, turn):
        radius, track, axle, _ = pilot.calibration.geometry
        delta = turn * track * 0.5
        desired = np.array([speed - delta, speed + delta])
        desired /= max(radius, max(abs(desired)) / 7.0)
        limit = 12 * self.dt
        output = np.clip(desired, np.subtract(self.command, limit), np.add(self.command, limit))
        # Sweep the complete watchdog interval, including the offset axle pivot.
        for dt in (0.1, 0.2, 0.3):
            turn = (output[1] - output[0]) * radius * dt / track
            end = (
                pilot.xy
                + direction(pilot.yaw + turn / 2) * (output.mean() * radius * dt)
                + (direction(pilot.yaw) - direction(pilot.yaw + turn)) * axle
            )
            if not self.clear(pilot, end, 0.015):
                raise ValueError("Command would cross a clearance margin")
        self.command = tuple(map(float, output))
        return self.command

    def step(self, pilot, now, counts, gyro, plane, vision, age):
        pilot.check_aircraft(now, plane)
        self.predict(pilot, now, counts, gyro)
        pair = self.correct(pilot, now, plane, vision, age)
        if not self.clear(pilot, pilot.xy):
            raise ValueError("No safe clearance for next command")
        if self.last_fix is None:
            if now - self.started >= 2:
                raise ValueError("No reliable view of the release pose")
            return STOP
        if now - self.last_fix > 1.25 or self.missing_m > 0.10:
            raise ValueError("Tag outage exceeded odometry limit")
        if pilot.phase == "reverse":
            if abs(pilot.yaw) > 0.2 or self.distance > 0.235 or now - self.started > 5:
                raise ValueError("Initial reverse limit")
            if pilot.xy[0] > -0.390:
                return self.drive(pilot, -0.071, -2 * pilot.yaw)
            pilot.phase = "drive"
        delta = pilot.target - pilot.xy
        distance = np.linalg.norm(delta)
        bearing = math.atan2(-pilot.xy[1], -pilot.xy[0])
        if pilot.phase == "drive" and distance > 0.018:
            off = wrap(math.atan2(-delta[1], -delta[0]) - bearing)
            error = wrap(bearing + np.clip(off, -0.70, 0.70) - pilot.yaw)
            speed = -min(0.092, distance) * max(0, 1 - 1.6 * abs(error))
            return self.drive(pilot, speed, np.clip(2.2 * error, -0.85, 0.85))
        if pilot.phase != "settle":
            pilot.phase = "settle"
            pilot.delivery.samples.clear()
            self.last_pair = None
        angle = wrap(bearing - pilot.yaw)
        if abs(angle) > 0.075:
            self.park_since = None
            return self.drive(pilot, 0, np.clip(2 * angle, -0.6, 0.6))
        self.command = STOP
        if not self.stationary or self.last_pair is None or now - self.last_pair > 0.25:
            self.park_since = None
            pilot.delivery.samples.clear()
        elif pair is not None:
            if self.park_since is None:
                self.park_since = now
            elif now - self.park_since >= 0.85 and len(pilot.delivery.samples) >= 5:
                if any(
                    math.dist(p, pilot.target) > 0.075 or airframe_gap(p) < pilot.park_gap_m
                    for p in (pilot.xy, pair)
                ):
                    raise ValueError("Final parking position outside tolerance")
                pilot.ready = True
                pilot.phase = "ready"
        return STOP
