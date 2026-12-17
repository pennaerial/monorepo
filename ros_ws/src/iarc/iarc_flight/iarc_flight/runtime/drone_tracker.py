"""Latest DroneState from each other drone, turned into predictions for the CBF."""

from __future__ import annotations

import math
from typing import Any

import numpy as np

from iarc_flight.controllers.base import DronePrediction
from iarc_flight.controllers.cbf_mpc import predict_constant_velocity

R_EARTH = 6371000.0  # m, matches PX4's local frame (geo.h CONSTANTS_RADIUS_OF_EARTH)


def to_local(lat: float, lon: float, alt: float, origin: tuple[float, float, float]) -> np.ndarray:
    """lat/lon/alt to NED metres relative to origin (ref_lat, ref_lon, ref_alt), flat earth, fine within a few km."""
    ref_lat, ref_lon, ref_alt = origin
    north = math.radians(lat - ref_lat) * R_EARTH
    east = math.radians(lon - ref_lon) * R_EARTH * math.cos(math.radians(ref_lat))
    down = -(alt - ref_alt)

    return np.array([north, east, down])


class DroneTracker:
    """Keeps the latest message from each other drone, with our time when it arrived."""

    def __init__(self, timeout: float) -> None:
        self.timeout = timeout  # s, older than this and a drone is ignored
        self.latest: dict[str, tuple[Any, float]] = {}  # name -> (message, receive time)

    def update(self, msg: Any, now: float) -> None:
        values = [msg.lat, msg.lon, msg.alt, msg.eph, msg.epv, *msg.velocity_ned]
        if not np.all(np.isfinite(values)):
            return  # A NaN reaching the controller makes every solve raise
        self.latest[msg.vehicle_name] = (msg, now)

    def fresh(self, now: float) -> list[tuple[Any, float]]:
        """(message, age in s) for drones heard within timeout seconds with silent drones left out."""
        return [(msg, now - t) for msg, t in self.latest.values() if now - t <= self.timeout]

    def lost(self, now: float, origin: tuple[float, float, float], min_height: float) -> list[str]:
        """Drones that went silent while last seen above min_height (a drone on the ground can't hit us)."""
        lost = []
        for name, (msg, t) in self.latest.items():
            height = -to_local(msg.lat, msg.lon, msg.alt, origin)[2]
            if now - t > self.timeout and height > min_height:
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
        """Fresh drones' predictions in our NED, closest first.
        own_error is our (eph, epv): their position relative to us carries both GPS errors."""
        preds = []
        for msg, age in self.fresh(now):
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

    def unheard(self, names: list[str]) -> list[str]:
        """Names we have never received a message from."""
        return [name for name in names if name not in self.latest]
