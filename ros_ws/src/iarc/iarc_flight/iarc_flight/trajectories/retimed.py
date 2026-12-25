import numpy as np

from iarc_flight.trajectories.base import Trajectory, TrajectoryPoint


class Retimed(Trajectory):
    """A trajectory as the path clock plays it from now on.

    `s` seconds from now the drone should be at path time `taus[s / dt]`, moving at
    `rates[s / dt]` of the planned speed. Controllers sample it from `s = 0`.
    """

    def __init__(self, trajectory: Trajectory, taus: np.ndarray, rates: np.ndarray, dt: float):
        self.trajectory = trajectory
        self.taus, self.rates, self.dt = taus, rates, dt
        self.steps = np.arange(len(taus))

    def sample(self, s: float) -> TrajectoryPoint:
        step = s / self.dt
        rate = float(np.interp(step, self.steps, self.rates))
        p = self.trajectory.sample(float(np.interp(step, self.steps, self.taus)))
        return TrajectoryPoint(p.position, rate * p.velocity, rate**2 * p.acceleration, p.yaw)

    def done(self, s: float) -> bool:
        return self.trajectory.done(float(self.taus[0]))
