"""Alpha-beta filter for the UGV position (north, east). Uses the MESSAGE timestamp, not arrival time."""
import math


class TargetEstimator:
    def __init__(self, alpha=0.6, beta=0.1, reinit_gap=2.0, max_speed=5.0):
        self.alpha, self.beta = alpha, beta
        self.reinit_gap, self.max_speed = reinit_gap, max_speed
        self.t = None
        self.n = self.e = self.vn = self.ve = 0.0

    @property
    def ready(self):
        return self.t is not None

    def update(self, t, n, e):
        """Feed one measurement. Returns False if it was ignored (duplicate / out of order)."""
        if self.t is None or t - self.t > self.reinit_gap:
            self.t, self.n, self.e, self.vn, self.ve = t, n, e, 0.0, 0.0
            return True
        dt = t - self.t
        if dt <= 0.0:
            return False
        pn, pe = self.n + self.vn * dt, self.e + self.ve * dt
        rn, re = n - pn, e - pe
        self.n, self.e = pn + self.alpha * rn, pe + self.alpha * re
        self.vn += self.beta * rn / dt
        self.ve += self.beta * re / dt
        sp = math.hypot(self.vn, self.ve)
        if sp > self.max_speed:
            self.vn, self.ve = self.vn * self.max_speed / sp, self.ve * self.max_speed / sp
        self.t = t
        return True

    def position(self, t, max_extrap=1.0):
        """Position predicted to time t (extrapolation limited so we never trust a long-old pose)."""
        dt = min(max(t - self.t, 0.0), max_extrap)
        return (self.n + self.vn * dt, self.e + self.ve * dt)

    def velocity(self):
        return (self.vn, self.ve)
