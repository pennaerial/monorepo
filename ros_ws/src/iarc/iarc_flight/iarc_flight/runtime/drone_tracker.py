"""Latest DroneState from each other drone, turned into predictions for the CBF."""

from __future__ import annotations

from typing import Any


class DroneTracker:
    """Keeps the latest message from each other drone, with our time when it arrived."""

    def __init__(self, timeout: float) -> None:
        self.timeout = timeout  # s, older than this and a drone is ignored
        self.latest: dict[str, tuple[Any, float]] = {}  # name -> (message, receive time)

    def update(self, msg: Any, now: float) -> None:
        self.latest[msg.vehicle_name] = (msg, now)
