from __future__ import annotations

import math
from typing import Literal

import numpy as np
from pydantic import Field, model_validator

from iarc_flight.trajectories.base import Trajectory, TrajectoryConfigBase, TrajectoryPoint


class FigureEightConfig(TrajectoryConfigBase):
    type: Literal["figure_eight"] = "figure_eight"
    length: float = Field(default=12.0, gt=0)  # m, end to end along `heading`
    width: float = Field(default=6.0, gt=0)  # m, across each loop
    heading: float = 0.0  # rad, direction of the long axis in local NED (0 = north)
    period: float = Field(default=20.0, gt=0)  # s per lap at full speed
    ramp: float = Field(default=3.0, gt=0)  # s to speed up from rest, and to slow down at the end
    laps: float = Field(default=1.0, gt=0)
    reverse: bool = False  # fly each loop the other way round
    altitude: float | None = None  # m above the origin, None keeps the current height
    face_velocity: bool = True  # yaw along the path, otherwise hold the starting yaw

    @model_validator(mode="after")
    def _check(self) -> FigureEightConfig:
        if self.laps * self.period < self.ramp:
            raise ValueError("laps * period must be at least ramp, or it can't reach full speed")
        return self

    def build(self, start: np.ndarray, yaw: float) -> FigureEight:
        return FigureEight(self, start, yaw)


class FigureEight(Trajectory):
    """Figure eight whose crossing point is where the drone starts.

    With `a` along the long axis and `b` across it, the path is
    a = length / 2 * sin(angle), b = width / 2 * sin(2 * angle). The angle speeds up
    from rest over `ramp` seconds, runs at one lap per `period`, and slows to rest at the end.
    """

    def __init__(self, c: FigureEightConfig, start: np.ndarray, yaw: float) -> None:
        self.c = c
        self.start_yaw = yaw
        self.center = np.array([start[0], start[1]])
        self.altitude = c.altitude if c.altitude is not None else -start[2]
        self.rate = 2 * math.pi / c.period  # rad/s at full speed
        self.end_angle = 2 * math.pi * c.laps
        self.total_time = self.end_angle / self.rate + c.ramp
        cos, sin = math.cos(c.heading), math.sin(c.heading)
        self.axes = np.array([[cos, -sin], [sin, cos]])  # columns: long axis, across

    def _angle(self, t: float) -> tuple[float, float, float]:
        """Angle and its first two time derivatives at time t."""
        ramp, w, T = self.c.ramp, self.rate, self.total_time
        if t <= 0:
            return 0.0, 0.0, 0.0
        if t < ramp:
            return 0.5 * w * t**2 / ramp, w * t / ramp, w / ramp
        if t <= T - ramp:
            return w * (t - 0.5 * ramp), w, 0.0
        if t < T:
            left = T - t
            return self.end_angle - 0.5 * w * left**2 / ramp, w * left / ramp, -w / ramp
        return self.end_angle, 0.0, 0.0

    def done(self, t: float) -> bool:
        return t >= self.total_time

    def sample(self, t: float) -> TrajectoryPoint:
        angle, rate, accel = self._angle(t)
        half_length = 0.5 * self.c.length
        half_width = (-0.5 if self.c.reverse else 0.5) * self.c.width
        s1, c1, s2, c2 = math.sin(angle), math.cos(angle), math.sin(2 * angle), math.cos(2 * angle)

        # Along the long axis and across it: position and its first two derivatives by angle
        p = np.array([half_length * s1, half_width * s2])
        dp = np.array([half_length * c1, 2 * half_width * c2])
        ddp = np.array([-half_length * s1, -4 * half_width * s2])

        position = np.append(self.center + self.axes @ p, -self.altitude)
        velocity = np.append(self.axes @ (dp * rate), 0.0)
        acceleration = np.append(self.axes @ (ddp * rate**2 + dp * accel), 0.0)
        along = self.axes @ dp  # direction of travel, defined even at rest
        yaw = math.atan2(along[1], along[0]) if self.c.face_velocity else self.start_yaw
        return TrajectoryPoint(position, velocity, acceleration, yaw)
