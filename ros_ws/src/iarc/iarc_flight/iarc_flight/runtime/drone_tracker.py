"""Latest DroneState from each other drone, turned into predictions for the CBF."""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Any

import numpy as np

from iarc_flight.controllers.base import DronePrediction

R_EARTH = 6371000.0  # m, matches PX4's local frame (geo.h CONSTANTS_RADIUS_OF_EARTH)


def predict_constant_velocity(q, w, dt: float, horizon: int) -> np.ndarray:
    """Predict another drone's positions over the horizon, assuming it keeps its current velocity.
    q: (3,) position in NED frame
    w: (3,) velocity in NED frame
    dt: seconds per step
    horizon: number of steps to predict
    returns: (3, horizon+1) positions in NED frame, including the current position"""
    q = np.asarray(q, dtype=float)
    w = np.asarray(w, dtype=float)
    return np.column_stack([q + k * dt * w for k in range(horizon + 1)])


def to_local(lat: float, lon: float, alt: float, origin: tuple[float, float, float]) -> np.ndarray:
    """lat/lon/alt to NED metres relative to origin (ref_lat, ref_lon, ref_alt), flat earth, fine within a few km."""
    ref_lat, ref_lon, ref_alt = origin
    north = math.radians(lat - ref_lat) * R_EARTH
    east = math.radians(lon - ref_lon) * R_EARTH * math.cos(math.radians(ref_lat))
    down = -(alt - ref_alt)

    return np.array([north, east, down])


def from_local(ned: np.ndarray, origin: tuple[float, float, float]) -> tuple[float, float, float]:
    """NED metres relative to origin back to lat/lon/alt, the inverse of to_local."""
    ref_lat, ref_lon, ref_alt = origin
    north, east, down = ned
    lat = ref_lat + math.degrees(north / R_EARTH)
    lon = ref_lon + math.degrees(east / (R_EARTH * math.cos(math.radians(ref_lat))))
    return lat, lon, ref_alt - down


@dataclass
class Link:
    """Message timing from one drone, for logging how well we hear it."""

    first: float  # s, receive time of its first message
    last: float  # s, receive time of its latest message
    count: int = 1
    gap: float = 0.0  # s, between its latest two messages
    gaps: int = 0  # gaps over gap_warn
    worst_gap: float = 0.0  # s
    dropouts: int = 0  # times it went silent for longer than timeout
    silent_time: float = 0.0  # s, summed over its dropouts
    silent: bool = False  # silent right now


class DroneTracker:
    """Keeps the latest message from each other drone, with our time when it arrived."""

    def __init__(self, timeout: float, gap_warn: float) -> None:
        self.timeout = timeout  # s, older than this and a drone is ignored
        self.gap_warn = gap_warn  # s, longer gaps are counted as missed messages
        self.latest: dict[str, tuple[Any, float]] = {}  # name -> (message, receive time)
        self.links: dict[str, Link] = {}

    def update(self, msg: Any, now: float) -> Link | None:
        """Stores msg and returns its drone's link, or None if the message was rejected."""
        name = msg.vehicle_name
        values = [msg.lat, msg.lon, msg.alt, msg.eph, msg.epv, *msg.velocity_ned]
        if not name or not np.all(np.isfinite(values)):
            return None  # A NaN reaching the controller makes every solve raise
        self.latest[name] = (msg, now)
        link = self.links.get(name)
        if link is None:
            link = self.links[name] = Link(first=now, last=now)
            return link
        link.gap, link.last = now - link.last, now
        link.count += 1
        link.worst_gap = max(link.worst_gap, link.gap)
        if link.gap > self.gap_warn:
            link.gaps += 1
        if link.gap > self.timeout:
            if not link.silent:
                link.dropouts += 1  # went silent between two went_silent checks
            link.silent_time += link.gap
        link.silent = False
        return link

    def went_silent(self, now: float) -> list[str]:
        """Drones that just passed timeout with no message, each reported once per dropout."""
        names = []
        for name, link in self.links.items():
            if not link.silent and now - link.last > self.timeout:
                link.silent = True
                link.dropouts += 1
                names.append(name)
        return names

    def summary(self) -> list[str]:
        """One line per drone heard: message rate, gaps, worst gap and dropouts."""
        lines = []
        for name, link in self.links.items():
            span = link.last - link.first
            rate = (link.count - 1) / span if span > 0 else 0.0
            lines.append(
                f"{name}: {rate:.1f} Hz over {span:.0f} s, {link.gaps} gaps over "
                f"{self.gap_warn * 1000:.0f} ms, worst {link.worst_gap * 1000:.0f} ms, "
                f"{link.dropouts} dropouts ({link.silent_time:.1f} s silent)"
            )
        return lines

    def fresh(self, now: float) -> list[tuple[Any, float]]:
        """(message, age in s) for drones heard within timeout seconds with silent drones left out."""
        return [(msg, now - t) for msg, t in self.latest.values() if now - t <= self.timeout]

    def fresh_names(self, now: float) -> list[str]:
        """Names of other drones heard within timeout seconds (armed or disarmed)."""
        return [msg.vehicle_name for msg, _ in self.fresh(now)]

    def lost(self, now: float, origin: tuple[float, float, float], min_height: float) -> list[str]:
        """Drones that went silent while armed and above min_height.

        Checking both armed and height avoids false drone_loss from both a disarmed drone on the
        pad (even with baro drift) and a landing drone whose node exits right after touchdown
        before broadcasting armed=False.
        """
        lost = []
        for name, (msg, t) in self.latest.items():
            height = -to_local(msg.lat, msg.lon, msg.alt, origin)[2]
            if now - t > self.timeout and msg.armed and height > min_height:
                lost.append(name)
        return lost

    def predictions(
        self,
        now: float,
        origin: tuple[float, float, float],
        p_now: np.ndarray,
        dt: float,
        horizon: int,
        max_drones: int,
        own_error: tuple[float, float],
    ) -> list[DronePrediction]:
        """Fresh armed drones' predictions in our NED, closest first.
        own_error is our (eph, epv): their position relative to us carries both GPS errors."""
        preds = []
        for msg, age in self.fresh(now):
            if not msg.armed:
                continue  # Disarmed drones sit on the ground and cannot collide with us
            w = np.asarray(msg.velocity_ned, dtype=float)
            # Where it is now, not when it sent
            q = to_local(msg.lat, msg.lon, msg.alt, origin) + age * w
            preds.append(
                DronePrediction(
                    q=predict_constant_velocity(q, w, dt, horizon),
                    # Independent errors add in quadrature
                    err_h=math.hypot(msg.eph, own_error[0]),
                    err_v=math.hypot(msg.epv, own_error[1]),
                    age=age,
                )
            )
        preds.sort(key=lambda d: np.linalg.norm(d.q[:, 0] - p_now))
        return preds[:max_drones]
