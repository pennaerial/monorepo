"""Forward standard-lens delivery on the companion, using the portable planner's target."""

import math
from collections import deque

import numpy as np

from payload.delivery import BACK, FINS, FRONT, SPAR, vector
from payload.dlz import EDGE_RESERVE, HALF_PLANE, ROVER_RADIUS, SPAR_OFFSET, airframe_gap, direction

STOP = (0.0, 0.0)


def wrap(angle):
    return math.remainder(angle, math.tau)


class TrackedDelivery:
    """Use tag 21 to start, track a visible wing during turns and insist on a pair to park."""

    def __init__(self):
        self.previous = None
        self.command = STOP
        self.distance = self.disagreement = self.missing_m = 0.0
        self.stall_since = self.park_since = self.last_fix = self.started = None
        self.first_fix = False
        self.next_waypoint = 0
        self.last_pair = None
        self.stationary = False
        self.last_seen_stamp = 0
        self.skipped_rim_fix = False
        self.view_offset = 0.0
        self.single_since = None
        self.views = []
        self.recheck_since = None
        self.trim = None
        self.trimmed = False
        self.last_spar = None
        self.spar_window = deque(maxlen=12)

    @staticmethod
    def clear(pilot, xy, edge_margin=0.025):
        return (
            pilot.landing.edge_gap(xy) >= max(0.0, pilot.edge_floor + edge_margin - 0.025)
            and airframe_gap(xy) >= 0.006
            and (pilot.peer is None or math.dist(pilot.peer, xy) >= pilot.peer_floor)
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
        # A route around both fins may still be approaching the corner
        # at 45 seconds. Keep its watchdog bounded and the independent
        # mission clock active throughout. No extra time for lost feedback.
        limit = 65.0 if pilot.transit_delivery else 45.0
        if not 0 < self.dt <= 0.22 or now - self.started > limit:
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
        self.last_travel = ds
        self.last_turn = turn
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
        # A side exit can pass the end of a fin within a few millimetres
        # of the normal x cutoff. Beyond the entire wing, allow both the
        # wheel estimate and the new fix to confirm which side we're on.
        beyond_fin = (
            self.first_fix
            and pilot.phase != "reverse"
            and abs(observed[1]) > HALF_PLANE[1] + ROVER_RADIUS
            and abs(pilot.xy[1]) > HALF_PLANE[1] + ROVER_RADIUS
            and pilot.xy[0] < -HALF_PLANE[0] - pilot.calibration.geometry[2]
        )
        side_limit = -HALF_PLANE[0] - pilot.calibration.geometry[2] if beyond_fin else -0.24
        # Rounding a fin is the only delivery maneuver that can expose
        # the rear tags. Both odometry and the image must agree on the face.
        around = pilot.transit_delivery and self.first_fix and pilot.phase != "reverse"
        if around:
            # Looking down the span, a fin and wing can both be visible
            # beyond the tip even when x is inside the wing's thickness.
            outside = min(abs(observed[1]), abs(pilot.xy[1])) > HALF_PLANE[1] + ROVER_RADIUS
            limit = 0.025 if outside and not FINS.isdisjoint(seen) else HALF_PLANE[0]
            valid_face = (
                seen <= FINS
                or seen <= FRONT | FINS
                and max(observed[0], pilot.xy[0]) < -limit
                or seen <= BACK | FINS
                and min(observed[0], pilot.xy[0]) > limit
            )
        else:
            valid_face = seen <= FRONT | FINS and observed[0] < side_limit
        error = observed - pilot.xy
        angle = wrap(yaw - pilot.yaw)
        if around and age and self.dt > 0:
            # The frame was exposed before this encoder interval ended.
            # Compare it with the pose at exposure, not the moving axle
            # half a wheel turn farther along the arc.
            fraction = min(1.0, age / self.dt)
            back = fraction * self.last_turn
            arm = pilot.calibration.geometry[2]
            error += direction(pilot.yaw - back / 2) * (fraction * self.last_travel)
            error += (direction(pilot.yaw - back) - direction(pilot.yaw)) * arm
            angle = wrap(angle + back)
        if (
            not 0 <= age <= 0.15
            or stamp <= self.last_seen_stamp
            or not ids
            or len(ids) != len(seen)
            or not valid_face
            or FINS <= seen
            or (26 in seen and observed[1] <= 0.41)
            or (27 in seen and observed[1] >= -0.41)
            or not abs(yaw) <= math.pi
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
        # Single-tag lateral error can exceed a submillimetre release
        # margin. At a calibrated dock, keep the encoder position
        # and use only heading while reversing or starting a turn
        # that increases clearance.
        edge = pilot.landing.edge_gap(pilot.xy)
        immediate_turn = (
            pilot.delivery_only
            and pilot.transit_delivery
            and len(pilot.route) > 0
            and pilot.reverse_switch >= pilot.dock[0] - 0.002
            and pilot.phase in ("reverse", "drive")
            and self.distance < 0.010
            and abs(pilot.yaw) < 0.20
        )
        inward = pilot.xy - 0.010 * direction(pilot.yaw)
        if immediate_turn:
            turn = math.copysign(0.10, pilot.xy[1] - pilot.route[0][1])
            inward = pilot.xy + pilot.calibration.geometry[2] * (
                direction(pilot.yaw) - direction(pilot.yaw + turn)
            )
        rim_fix = (
            (pilot.simulation or pilot.calibration.compact_delivery)
            and (pilot.phase == "reverse" or immediate_turn)
            and seen == {SPAR}
            and 0 <= edge < 0.004
            and pilot.landing.edge_gap(observed) >= -0.002
            and np.linalg.norm(error) < 0.008
            and pilot.landing.edge_gap(inward) > edge
            and airframe_gap(observed) >= 0.006
            and (pilot.peer is None or math.dist(pilot.peer, observed) >= pilot.peer_floor)
        )
        if not rim_fix and not self.clear(pilot, observed, 0.01):
            # One noisy wing print can put the base just outside the
            # survey beside a fin. Reject one frame only when the recent
            # track is still inside and the measurement shows no outward
            # motion. No correction or extension of the odometry budget.
            if (
                around
                and (pilot.simulation or pilot.calibration.compact_delivery)
                and pilot.phase == "drive"
                and not pair
                and not self.skipped_rim_fix
                and not self.stationary
                and self.last_fix is not None
                and now - self.last_fix <= 0.35
                and age > 0
                and -0.002 <= pilot.landing.edge_gap(observed) < 0
                and np.linalg.norm(error) < 0.015
                and edge >= 0.005
                and pilot.landing.edge_gap(pilot.xy + error) >= pilot.landing.edge_gap(observed)
                and self.clear(pilot, pilot.xy)
                and airframe_gap(observed) >= 0.006
                and (pilot.peer is None or math.dist(pilot.peer, observed) >= pilot.peer_floor)
            ):
                self.last_seen_stamp = stamp
                self.skipped_rim_fix = True
                pilot.rejection = "Discarded delayed single-tag observation at the rim"
                return None
            raise ValueError("Visual position crosses a clearance margin")
        self.first_fix = True
        self.skipped_rim_fix = False
        self.last_seen_stamp = stamp
        self.last_fix = now - age
        if SPAR in seen:
            self.last_spar = self.last_fix
        if seen == {SPAR} and pilot.phase == "settle" and self.stationary and not self.trimmed:
            if self.spar_window and now - self.spar_window[-1][0] > 0.25:
                self.spar_window.clear()
            self.spar_window.append((now, observed))
        else:
            self.spar_window.clear()
        self.missing_m = 0.0
        # One oblique print can trade a little yaw for a large lateral
        # error. Repeating that correction through a turn makes it grow.
        # Keep wheel position and use only heading from a distant wing or
        # fin. A new pair can correct both coordinates immediately.
        if pair or SPAR in seen:
            use_position = True
        elif seen <= FINS:
            use_position = math.dist(observed, (-0.048, math.copysign(0.41, observed[1]))) <= 0.75
        else:
            use_position = np.linalg.norm(observed) < 0.95
        if use_position and not rim_fix:
            pilot.xy += error * (0.40 if pair else 0.14)
        pilot.yaw = wrap(pilot.yaw + angle * (0.35 if pair else 0.08))
        if pair:
            self.last_pair = now - age
            pilot.fix = pilot.delivery.observe(stamp, now, plane, base, ids)
            return observed
        pilot.fix = plane.coordinates(pilot.delivery.lever + pilot.delivery.map_to_frd @ base)
        return None

    def drive(self, pilot, speed, turn, *, steering=False):
        radius, track, axle, _ = pilot.calibration.geometry
        delta = turn * track * 0.5
        desired = np.array([speed - delta, speed + delta])
        desired /= max(radius, max(abs(desired)) / 7.0)
        desired = np.clip(desired, -7.0, 7.0)
        limit = 12 * self.dt
        output = np.clip(desired, np.subtract(self.command, limit), np.add(self.command, limit))

        # Losing the wing can request a pure pivot mid-reverse. The
        # outside track keeps backing up while the inside one brakes.
        # Stop that coast if the peer is behind the rear of the body.
        # Once alongside, stopping for every scan can strand A halfway
        # through the pass. The swept clearance check still applies.
        if (
            pilot.peer is not None
            and pilot.phase == "drive"
            and speed == 0.0
            and output.sum() < -0.02
            and math.dist(pilot.xy, pilot.peer) < 0.32
            and (pilot.xy - pilot.peer).dot(direction(pilot.yaw)) > ROVER_RADIUS
        ):
            output = np.clip(
                (0.0, 0.0), np.subtract(self.command, limit), np.add(self.command, limit)
            )

        # Project the trailing base, including its swing about the drive axle.
        def sweep(rates):
            velocity = (rates[0] + rates[1]) * radius / 2
            omega = (rates[1] - rates[0]) * radius / track
            for dt in (0.1, 0.2, 0.3):
                yaw = pilot.yaw + omega * dt
                yield (
                    pilot.xy
                    + direction(pilot.yaw + omega * dt / 2) * (velocity * dt)
                    + (direction(pilot.yaw) - direction(yaw)) * axle
                )

        # A and B may have localized on different flights. Aim for 50 mm
        # beyond the minimum center separation near the parked rover. If the
        # nominal ramp spends that buffer, try braking, coasting and speeding
        # up each wheel. Keep the commanded direction and leave stationary
        # camera scans alone. Recheck the winner against the live limits.
        passing = 0.32
        # Preserve a 40 mm steering margin while passing a tight intermediate
        # point. A larger correction here can turn the camera off the wing.
        if (
            pilot.peer is not None
            and pilot.phase == "drive"
            and self.next_waypoint + 1 < len(pilot.route)
            and math.dist(pilot.route[self.next_waypoint], pilot.peer) < passing
        ):
            passing = 0.31
        if pilot.transit_delivery:
            passing = 0.285 if pilot.peer_floor >= 0.27 else pilot.peer_floor
        elif pilot.peer is not None and self.next_waypoint + 1 == len(pilot.route):
            # A corner can be closer to B than the preferred passing
            # buffer. Do not brake forever just short of a legal stop.
            passing = min(passing, max(0.28, math.dist(pilot.target, pilot.peer) - 0.007))
        if (
            pilot.peer is not None
            and pilot.phase == "drive"
            and speed != 0.0
            and math.dist(pilot.xy, pilot.peer) < 0.40
            and any(math.dist(p, pilot.peer) < passing for p in sweep(output))
        ):

            def cost(candidate):
                # Weight the largest predicted shortfall per second more
                # heavily than a change in wheel speed. Both use m/s.
                risk = 0.0
                for i, end in enumerate(sweep(candidate), 1):
                    if not self.clear(pilot, end):
                        return math.inf
                    reserve = math.dist(end, pilot.peer) - passing
                    risk = max(risk, -reserve / (i * 0.1))
                return radius * math.dist(candidate, output) + 10.0 * risk

            choices = [output]
            for x in (-limit, 0, limit):
                for y in (-limit, 0, limit):
                    change = np.clip(np.add(self.command, (x, y)), -7.0, 7.0)
                    candidate_speed = change.mean() * radius
                    yaw_rate = abs(change[1] - change[0]) * radius / track
                    if (
                        -0.09 <= candidate_speed <= 0.06
                        and candidate_speed * speed >= 0
                        and yaw_rate < 1.1
                    ):
                        choices.append(change)
            output = min(choices, key=cost)

        if steering:
            # The tracks pivot around the front axle, so a spin beside the
            # spar can move the base into it. Keep the requested turn where
            # it fits, otherwise roll through it at the nearest reachable
            # pair of wheel rates. Never use this during a camera scan.
            def shortfall(rates):
                deficit = 0.0
                for p in sweep(rates):
                    if not self.clear(pilot, p, 0.015):
                        return math.inf
                    deficit = max(
                        deficit, 0.018 - airframe_gap(p), 0.009 - pilot.landing.edge_gap(p)
                    )
                    if pilot.peer is not None:
                        deficit = max(deficit, pilot.peer_floor + 0.006 - math.dist(p, pilot.peer))
                return deficit

            nominal = shortfall(output)
            if nominal > 0:
                best = 16.0 * nominal
                wish = output
                for left in (-limit, 0.0, limit):
                    for right in (-limit, 0.0, limit):
                        option = np.clip(np.add(self.command, (left, right)), -7.0, 7.0)
                        velocity = option.mean() * radius
                        omega = (option[1] - option[0]) * radius / track
                        if velocity > 0.035 or abs(omega) > 1.10:
                            continue
                        score = 16.0 * shortfall(option) + radius * math.dist(option, wish)
                        if score < best:
                            best = score
                            output = option

        for end in sweep(output):
            if not self.clear(pilot, end, 0.015):
                raise ValueError("Command would cross a clearance margin")
        self.command = tuple(map(float, output))
        return self.command

    def parking_view(self, pilot, now, bearing):
        """At close range the spar fills the frame. Aim between it and a wing print."""
        angle = wrap(bearing + self.view_offset - pilot.yaw)
        if (
            not self.stationary
            or abs(angle) > 0.075
            or now - self.last_fix > 0.25
            or (self.last_pair is not None and now - self.last_pair <= 0.25)
        ):
            self.single_since = None
        elif self.single_since is None:
            self.single_since = now
        elif self.views and now - self.single_since >= 0.60:
            # A turn pivots the camera base around the driven axle. Skip a
            # view if that swing would consume the parking or edge margin.
            axle = pilot.calibration.geometry[2]
            pivot = pilot.xy + direction(pilot.yaw) * axle
            while self.views:
                offset = self.views.pop()
                move = wrap(bearing + offset - pilot.yaw)
                points = [
                    pivot - direction(pilot.yaw + f * move) * axle for f in (0.25, 0.5, 0.75, 1)
                ]
                if all(
                    self.clear(pilot, p)
                    and airframe_gap(p) >= pilot.park_gap_m
                    and math.dist(p, pilot.target) <= 0.065
                    for p in points
                ):
                    self.view_offset = offset
                    self.single_since = None
                    return move
        # A view offset is a search direction. Brake on the first usable
        # pair. On the initial turn, do the same if rotating all the way
        # to the spar would swing the rear closer to a nearby rover.
        # Losing the pair resumes the turn. Saving still requires a new
        # stationary window of consistent measurements.
        if (
            self.last_pair is not None
            and now - self.last_pair <= 0.25
            and airframe_gap(pilot.xy) >= pilot.park_gap_m + 0.006
            and math.dist(pilot.xy, pilot.target) <= 0.065
        ):
            if self.view_offset:
                return 0.0
            axle = pilot.calibration.geometry[2]
            end = pilot.xy + (direction(pilot.yaw) - direction(bearing)) * axle
            # Near an edge, a turn back to the spar can swing the rear
            # out of the reserve. Brake on the pair we already have.
            gap = pilot.landing.edge_gap(pilot.xy)
            if gap < EDGE_RESERVE + 0.065 and pilot.landing.edge_gap(end) < gap:
                return 0.0
            if pilot.peer is not None:
                separation = math.dist(pilot.xy, pilot.peer)
                if separation < 0.40 and math.dist(end, pilot.peer) < separation:
                    return 0.0
        return angle

    def start_verification(self, pilot):
        self.park_since = self.last_pair = self.single_since = None
        self.spar_window.clear()
        self.view_offset = 0.0
        side = -1 if pilot.xy[1] >= 0 else 1
        self.views = [-side * 0.34, side * 0.34]
        # At a long, oblique stop the spar may disappear while the fin
        # stays visible. Try the outer field of view only if both small
        # offsets fail. Keep the normal two views for a close spar trim.
        if math.hypot(*pilot.xy) > 0.55:
            # Near an edge the axle can have just enough room to turn
            # eight degrees toward the fin. Try that smaller swing before
            # crossing the full field of view. Each pivot is checked above.
            self.views[:0] = [side * 0.53, -side * 0.53, -side * 0.14]
        pilot.delivery.samples.clear()

    def start_adjustment(self, pilot, now, distance, spar_only=False):
        self.trimmed = True
        self.trim = self.distance + distance, now + 1.7, pilot.yaw, spar_only
        return self.finish_reverse(pilot, now)

    def finish_reverse(self, pilot, now):
        """Complete one measured correction along the current heading, then brake."""
        finish, deadline, heading, spar_only = self.trim
        self.park_since = None
        pilot.delivery.samples.clear()
        if self.distance >= finish:
            self.trim = None
            self.command = STOP
            if spar_only:
                self.start_verification(pilot)
            return STOP
        reference = self.last_spar if spar_only else self.last_pair
        if (
            now >= deadline
            or reference is None
            or now - reference > 0.25
            or abs(wrap(pilot.yaw - heading)) > 0.10
        ):
            raise ValueError("Lost feedback during final parking adjustment")
        return self.drive(pilot, -0.025, 0.0)

    def adjustment_distance(self, pilot, observation, *, spar_only=False):
        # At long range the camera can overestimate separation during the
        # last turn. Only move when both stationary estimates point back
        # toward the target. Include another watchdog interval for coasting.
        if self.trimmed or self.recheck_since is not None:
            return 0.0
        back = -direction(pilot.yaw)
        points = (pilot.xy, observation)
        distance = min(0.033, min(float((pilot.target - p) @ back) for p in points))
        # A stop short of the target can also leave no room to
        # pivot far enough to see a second tag. Back toward the target
        # only after the other views and a steady spar have confirmed it.
        missed = spar_only and min(math.dist(p, pilot.target) for p in points) > 0.045
        if distance < 0.012 or (
            not missed and max(airframe_gap(p) for p in points) > pilot.park_gap_m + 0.012
        ):
            return 0.0
        if any(math.dist(point, pilot.target) > 0.075 for point in points):
            return 0.0
        # The longest correction may run out of room right at the edge.
        # Try smaller steps before giving up the single permitted move.
        while distance >= 0.012:
            travel = distance + 0.008
            for p in points:
                end = p + travel * back
                if (
                    math.dist(end, pilot.target) >= math.dist(p, pilot.target)
                    or airframe_gap(end) <= airframe_gap(p)
                    or not self.clear(pilot, end)
                    or (pilot.peer is not None and math.dist(p, pilot.peer) < 0.27 + travel)
                ):
                    break
            else:
                return distance
            distance -= 0.003
        return 0.0

    def spar_adjustment(self, pilot, now):
        """A stale turn can leave too little room to pivot for a pair."""
        fixes = self.spar_window
        if (
            self.views
            or self.last_pair is not None
            or self.single_since is None
            or now - self.single_since < 0.85
            or len(fixes) < 4
            or fixes[-1][0] != now
            or now - fixes[0][0] < 0.40
        ):
            return 0.0
        latest = fixes[-1][1]
        if np.linalg.norm(latest) > 0.55 or any(math.dist(p, latest) > 0.010 for _, p in fixes):
            return 0.0
        # A close, steady spar can guide the same one correction. It can
        # never supply a saved fix or bypass the new two-tag window.
        return self.adjustment_distance(pilot, latest, spar_only=True)

    def pivot_for_stop(self, pilot, pair):
        # At long range one camera angle can bias even a stable tag pair.
        # Try one more view only if the offset axle moves both position
        # estimates inside tolerance. Never shift the requested target.
        if self.trimmed or self.recheck_since is not None or math.hypot(*pilot.xy) < 1.60:
            return False
        arm = pilot.calibration.geometry[2]
        for turn in (0.25, -0.25):
            shift = (direction(pilot.yaw) - direction(pilot.yaw + turn)) * arm
            if any(
                math.dist(point + shift, pilot.target) > 0.074
                or math.dist(point + shift, pilot.target) >= math.dist(point, pilot.target)
                or not self.clear(pilot, point, 0.025 + arm * abs(turn))
                or airframe_gap(point) < pilot.park_gap_m + arm * abs(turn) + 0.006
                or (
                    pilot.peer is not None and math.dist(pilot.peer, point) < 0.27 + arm * abs(turn)
                )
                for point in (pilot.xy, pair)
            ):
                continue
            self.trimmed = True
            self.start_verification(pilot)
            self.view_offset = wrap(pilot.yaw + turn - math.atan2(-pilot.xy[1], -pilot.xy[0]))
            return True
        return False

    def check_stop(self, pilot, now, pair):
        def within_target(point):
            # Leave some of the planner's 30 mm stopping allowance intact
            # for camera range bias. A borderline reading cannot certify a stop.
            return (
                math.dist(point, pilot.target) <= 0.075
                and airframe_gap(point) >= pilot.park_gap_m + 0.006
            )

        self.command = STOP
        recent = self.last_pair is not None and now - self.last_pair <= 0.25
        if self.recheck_since is not None and (
            now - self.recheck_since > 1.5
            or not self.stationary
            or not recent
            or not within_target(pilot.xy)
            or (pair is not None and not within_target(pair))
        ):
            raise ValueError("Could not confirm stationary parking position")
        if not self.stationary or not recent:
            self.park_since = None
            pilot.delivery.samples.clear()
        elif pair is not None:
            if self.park_since is None:
                self.park_since = now
            elif now - self.park_since >= 0.85 and not pilot.delivery.pending_stop(now):
                distance = self.adjustment_distance(pilot, pair)
                if distance:
                    return self.start_adjustment(pilot, now, distance)
                if not within_target(pilot.xy):
                    if self.pivot_for_stop(pilot, pair):
                        return STOP
                    raise ValueError("Final parking position outside tolerance")
                if not within_target(pair):
                    # A single noisy frame can straddle the minimum gap.
                    # Stay braked and require an entirely new stationary
                    # window. A second miss, motion or lost pair ends it.
                    self.recheck_since = now
                    self.park_since = None
                    pilot.delivery.samples.clear()
                    return STOP
                pilot.ready = True
                pilot.phase = "ready"
        return STOP

    def transit(self, pilot, now):
        """Back through the A* waypoints, including turns past the wing tips."""
        arm = pilot.calibration.geometry[2]
        pivot = pilot.xy + direction(pilot.yaw) * arm
        # Stop on a blind leg to regain a print before exhausting the
        # distance or time budget. Rotate about the stationary axle.
        if self.missing_m > 0.36 or now - self.last_fix > 4.5:
            side = math.copysign(0.41, pivot[1])
            target = np.array([-0.048, side]) if abs(pivot[1]) > 0.525 else np.zeros(2)
            look = target - pivot
            elapsed = now - self.last_fix
            # If the fin alone is too close or oblique to decode, sweep
            # across its neighbor before the outage budget expires.
            offset = (
                0.0 if elapsed < 6 else math.copysign(0.47, pivot[1]) * (1 if elapsed < 7 else -1)
            )
            angle = wrap(math.atan2(look[1], look[0]) + offset - pilot.yaw)
            return self.drive(pilot, 0.0, np.clip(3.0 * angle, -1.05, 1.05))
        # The wheel axle stays fixed during a pivot. Bring it to the point
        # that puts the *body* on the goal once the camera faces the plane.
        tight_stop = (
            pilot.close_pass
            and pilot.peer is not None
            and math.dist(pilot.target, pilot.peer) < pilot.peer_floor + 0.006
        )
        while self.next_waypoint + 1 < len(pilot.route):
            goal = pilot.route[self.next_waypoint]
            # In reverse the body leads the axle. Turning when that
            # leading edge arrives cuts the next corner by an axle offset.
            handover = 0.023
            if pilot.peer is not None and math.dist(pilot.xy, pilot.peer) < 0.315:
                # Lead the turn when the peer is already alongside.
                handover = 0.037
            if math.dist(pivot, goal) > handover:
                break
            self.next_waypoint += 1
        else:
            goal = pilot.target + direction(math.atan2(-pilot.target[1], -pilot.target[0])) * arm
            # Aim the axle away from the parked disk before pivoting for a
            # final view. This guide does not change the requested stop.
            if tight_stop:
                away = pilot.target - pilot.peer
                goal += away * (0.020 / math.hypot(*away))
            # A parked camera can verify a short stop if its final
            # approach is pinched by the peer or edge. B will replan.
            remaining = math.dist(pivot, goal)
            pinched = pilot.landing.edge_gap(pilot.xy) < 0.035 or (
                pilot.peer is not None and math.dist(pilot.xy, pilot.peer) < 0.30
            )
            # Let the camera verify a short stop before the offset axle
            # swings the rear past B or the rim. Both position estimates
            # must still pass the ordinary stationary tolerance.
            error = math.dist(pilot.xy, pilot.target)
            if (
                tight_stop
                and math.dist(pilot.xy, pilot.peer) < 0.24
                and error <= 0.063
                and airframe_gap(pilot.xy) >= pilot.park_gap_m + 0.012
            ):
                return None
            clearing = (
                pilot.delivery_only
                and pilot.park_gap_m <= 0.035
                and math.dist(pilot.target, pilot.dock[:2]) >= 0.20
            )
            if (clearing or pilot.park_gap_m < 0.025) and error <= 0.043:
                return None
            if remaining <= 0.014 or (
                pinched
                and remaining <= 0.032
                and math.dist(pilot.xy, pilot.target) <= 0.045
                and airframe_gap(pilot.xy) >= pilot.park_gap_m + 0.010
            ):
                return None
        delta = pivot - goal
        angle = wrap(math.atan2(delta[1], delta[0]) - pilot.yaw)
        distance = math.hypot(*delta)
        speed = -min(0.105, 1.45 * distance) if abs(angle) < 0.20 else 0.0
        if tight_stop and speed:
            extra = math.dist(pilot.xy, pilot.peer) - pilot.peer_floor
            speed = max(speed, -max(0.034, 1.5 * extra))
        return self.drive(pilot, speed, np.clip(3.2 * angle, -1.05, 1.05), steering=True)

    def step(self, pilot, now, counts, gyro, plane, vision, age):
        pilot.check_aircraft(now, plane)
        self.predict(pilot, now, counts, gyro)
        pair = self.correct(pilot, now, plane, vision, age)
        if pilot.peer is not None and pilot.peer_floor < 0.27 and not pilot.close_pass:
            # Ratchet the margin up as the gap opens. The 5 mm band
            # avoids reacting to sub-centimetre pose jitter.
            pilot.peer_floor = max(
                pilot.peer_floor, min(0.27, math.dist(pilot.xy, pilot.peer) - 0.005)
            )
        if not self.clear(pilot, pilot.xy):
            raise ValueError("No safe clearance for next command")
        if self.last_fix is None:
            if now - self.started >= 2:
                raise ValueError("No reliable view of the release pose")
            return STOP
        # The camera can face away from every print while passing a fin.
        # Bound dead reckoning by both elapsed time and distance. Only
        # fresh stationary pairs can authorize saving the final position.
        turn = pilot.transit_delivery and pilot.phase != "reverse"
        if now - self.last_fix > (8.0 if turn else 1.25) or self.missing_m > (
            0.60 if turn else 0.10
        ):
            raise ValueError("Tag outage exceeded odometry limit")
        if self.trim is not None:
            return self.finish_reverse(pilot, now)
        if self.recheck_since is not None:
            return self.check_stop(pilot, now, pair)
        if pilot.phase == "reverse":
            if (
                abs(pilot.yaw) > 0.2
                or self.distance > 0.235
                or now - self.started > (8 if pilot.transit_delivery else 5)
            ):
                raise ValueError("Initial reverse limit")
            if pilot.xy[0] > pilot.reverse_switch + (0.002 if pilot.transit_delivery else 0.0):
                speed = pilot.reverse_speed
                if pilot.transit_delivery:
                    # Begin braking before the ramp carries us over the edge.
                    room = pilot.landing.edge_gap(pilot.xy)
                    if pilot.peer is not None and pilot.peer[0] < pilot.xy[0]:
                        room = min(room, math.dist(pilot.xy, pilot.peer) - pilot.peer_floor)
                    speed = min(speed, max(0.004, (room - 0.001) * 1.8))
                return self.drive(pilot, -speed, -2 * pilot.yaw)
            pilot.phase = "drive"
        if pilot.transit_delivery and pilot.phase == "drive":
            command = self.transit(pilot, now)
            if command is not None:
                return command
        # Intermediate waypoints bypass a waiting rover. Only the final target
        # may enter the stationary two-tag verification window.
        while (
            self.next_waypoint + 1 < len(pilot.route)
            and math.dist(pilot.route[self.next_waypoint], pilot.xy) <= 0.025
        ):
            self.next_waypoint += 1
        if pilot.phase == "drive" and not pilot.transit_delivery:
            settle = pilot.guidance(
                pilot.storage,
                *pilot.xy,
                pilot.yaw,
                *pilot.route[self.next_waypoint],
                self.next_waypoint + 1 == len(pilot.route),
                now - self.last_fix >= 0.25,
                pilot.command,
            )
            if not settle:
                return self.drive(pilot, *pilot.command)
        bearing = math.atan2(-pilot.xy[1], -pilot.xy[0])
        if pilot.phase != "settle":
            pilot.phase = "settle"
            self.start_verification(pilot)
        angle = self.parking_view(pilot, now, bearing)
        # A small view change can bring a distant print back into focus. Keep
        # the same odometry timeout and collect new stationary samples after it.
        if now - self.last_fix > 0.35 and abs(angle) <= 0.075:
            self.park_since = None
            pilot.delivery.samples.clear()
            return self.drive(pilot, 0, math.copysign(0.18, angle))
        if abs(angle) > 0.075:
            self.park_since = None
            return self.drive(pilot, 0, np.clip(2 * angle, -0.6, 0.6))
        distance = self.spar_adjustment(pilot, now)
        if distance:
            return self.start_adjustment(pilot, now, distance, spar_only=True)
        return self.check_stop(pilot, now, pair)
