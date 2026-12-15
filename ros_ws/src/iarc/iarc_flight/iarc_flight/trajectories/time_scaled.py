from iarc_flight.trajectories.base import Trajectory, TrajectoryPoint


class TimeScaled(Trajectory):
    """Another trajectory run at s times its speed from t_now on, so a drone behind it can catch up"""

    def __init__(self, inner: Trajectory, t_now: float, s: float) -> None:
        self.inner, self.t_now, self.s = inner, t_now, s

    def sample(self, t: float) -> TrajectoryPoint:
        # t maps to t_now + s * (t - t_now) on the inner path, so velocity scales by s, accel by s^2
        p = self.inner.sample(self.t_now + self.s * (t - self.t_now))
        return TrajectoryPoint(p.position, self.s * p.velocity, self.s**2 * p.acceleration, p.yaw)

    def done(self, t: float) -> bool:
        return self.inner.done(t)
