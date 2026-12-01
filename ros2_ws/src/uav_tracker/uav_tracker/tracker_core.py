"""ROS-free tracker brain: ingest UGV poses, step once per control tick, return a velocity command.
The ROS node is a thin wrapper around this class, so everything here is unit-testable."""
import math
from collections import deque
from dataclasses import dataclass
from typing import Optional

from .controller import SpiralSearch, horizontal_velocity, vertical_velocity
from .estimator import TargetEstimator
from .state_machine import Inputs, MissionStateMachine, Params, State


@dataclass
class Gains:
    kp_xy: float = 1.0
    v_max_xy: float = 4.0
    v_search: float = 3.0
    kp_z: float = 1.0
    v_max_up: float = 1.5
    v_max_down: float = 0.7
    ff_gain: float = 0.8
    land_offset_n: float = 0.8      # land this far north of the UGV ("beside" it, not on top)
    land_cut_alt: float = 0.3       # below this altitude, hand over to the autopilot land command
    land_descent_radius: float = 0.7
    speed_window: float = 3.0       # s of measurements used to judge "UGV stopped"


@dataclass
class Command:
    vn: float
    ve: float
    vd: float
    state: State
    request_land: bool
    horiz_dist: Optional[float]
    pose_age: Optional[float]


class TrackerCore:
    def __init__(self, params: Params = None, gains: Gains = None):
        self.p = params or Params()
        self.g = gains or Gains()
        self.sm = MissionStateMachine(self.p)
        self.est = TargetEstimator()
        self.search = SpiralSearch(speed=self.g.v_search)
        self._last_stamp: Optional[float] = None
        self._last_now: Optional[float] = None
        self._hist = deque()

    # ---- input ---------------------------------------------------------------------------
    def on_ugv_pose(self, stamp, n, e):
        """Local NED position of the UGV with its message timestamp (seconds)."""
        if not all(math.isfinite(v) for v in (stamp, n, e)):
            return False                                  # never use NaN / inf
        if self._last_stamp is not None and stamp <= self._last_stamp:
            return False                                  # old / duplicate / out-of-order
        if not self.est.update(stamp, n, e):
            return False
        self._last_stamp = stamp
        self._hist.append((stamp, n, e))
        while self._hist and self._hist[0][0] < stamp - self.g.speed_window:
            self._hist.popleft()
        return True

    def _ugv_speed(self):
        """UGV speed from a least-squares line fit over the recent window.
        Much less noisy than differencing two noisy positions."""
        h = self._hist
        if len(h) < 8 or h[-1][0] - h[0][0] < 0.8 * self.g.speed_window:
            return None
        tm = sum(x[0] for x in h) / len(h)
        nm = sum(x[1] for x in h) / len(h)
        em = sum(x[2] for x in h) / len(h)
        stt = sum((x[0] - tm) ** 2 for x in h)
        if stt <= 0.0:
            return None
        sn = sum((x[0] - tm) * (x[1] - nm) for x in h) / stt
        se = sum((x[0] - tm) * (x[2] - em) for x in h) / stt
        return math.hypot(sn, se)

    # ---- control tick --------------------------------------------------------------------
    def step(self, now, uav_n, uav_e, uav_d, disarmed=False):
        g, p = self.g, self.p
        dt = 0.05 if self._last_now is None else max(now - self._last_now, 1e-3)
        self._last_now = now
        alt = -uav_d

        age = None if self._last_stamp is None else now - self._last_stamp
        tgt = self.est.position(now) if self.est.ready else None
        dist = None if tgt is None else math.hypot(tgt[0] - uav_n, tgt[1] - uav_e)

        prev = self.sm.state
        state = self.sm.update(Inputs(now, age, alt, dist, self._ugv_speed(), disarmed))
        if state is State.SEARCH and prev is not State.SEARCH:
            c = (self.est.n, self.est.e) if self.est.ready else (uav_n, uav_e)
            self.search.reset(*c)

        vn = ve = 0.0
        vd = vertical_velocity(alt, p.hover_alt, g.kp_z, g.v_max_up, g.v_max_down)
        request_land = False

        if state is State.TRACK and tgt is not None:
            fn, fe = self.est.velocity()
            vn, ve = horizontal_velocity(tgt[0] - uav_n, tgt[1] - uav_e, g.kp_xy, g.v_max_xy,
                                         g.ff_gain * fn, g.ff_gain * fe)
        elif state is State.SEARCH:
            sn, se = self.search.step(dt)
            vn, ve = horizontal_velocity(sn - uav_n, se - uav_e, g.kp_xy, g.v_search)
        elif state is State.ASSIST and tgt is not None:
            vn, ve = horizontal_velocity(tgt[0] - uav_n, tgt[1] - uav_e, g.kp_xy, g.v_max_xy)
            vd = vertical_velocity(alt, p.assist_alt, g.kp_z, g.v_max_up, g.v_max_down)
        elif state is State.LAND and tgt is not None:
            ln, le = tgt[0] + g.land_offset_n, tgt[1]
            vn, ve = horizontal_velocity(ln - uav_n, le - uav_e, g.kp_xy, g.v_max_xy)
            close = math.hypot(ln - uav_n, le - uav_e) <= g.land_descent_radius
            vd = g.v_max_down if close else 0.0
            request_land = alt <= g.land_cut_alt and close
        elif state is State.DONE:
            vd = 0.0
        # HOLD: horizontal velocity stays 0, altitude held.
        return Command(vn, ve, vd, state, request_land, dist, age)
