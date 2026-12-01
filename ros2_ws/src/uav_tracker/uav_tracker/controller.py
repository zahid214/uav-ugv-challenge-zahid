"""Pure control helpers. All in NED: vd > 0 means DOWN."""
import math


def clamp(v, lo, hi):
    return max(lo, min(hi, v))


def horizontal_velocity(err_n, err_e, kp, vmax, ff_n=0.0, ff_e=0.0):
    """P control plus feed-forward, with the speed magnitude limited to vmax."""
    vn, ve = kp * err_n + ff_n, kp * err_e + ff_e
    sp = math.hypot(vn, ve)
    if sp > vmax:
        vn, ve = vn * vmax / sp, ve * vmax / sp
    return vn, ve


def vertical_velocity(alt, target_alt, kp, v_max_up, v_max_down):
    """Altitude is positive up; the returned vd is NED (positive down)."""
    vd = -kp * (target_alt - alt)
    return clamp(vd, -v_max_up, v_max_down)


class SpiralSearch:
    """Outward spiral around a centre at roughly constant speed."""

    def __init__(self, speed=3.0, growth=0.5, r_max=25.0):
        self.speed, self.growth, self.r_max = speed, growth, r_max
        self.reset(0.0, 0.0)

    def reset(self, c_n, c_e):
        self.c_n, self.c_e = c_n, c_e
        self.theta, self.r = 0.0, 0.0

    def step(self, dt):
        self.theta += self.speed / max(self.r, 2.0) * dt
        self.r = min(self.r + self.growth * dt, self.r_max)
        return (self.c_n + self.r * math.cos(self.theta),
                self.c_e + self.r * math.sin(self.theta))
