"""Pure-Python mission state machine (no ROS imports, so tests run without the simulator)."""
from dataclasses import dataclass
from enum import Enum, auto
from typing import Optional


class State(Enum):
    TAKEOFF = auto()
    SEARCH = auto()
    TRACK = auto()
    HOLD = auto()
    ASSIST = auto()
    LAND = auto()
    DONE = auto()


@dataclass
class Params:
    hover_alt: float = 5.0          # m
    tolerance: float = 2.0          # m, horizontal tracking tolerance (ASSIST needs UAV within it)
    alt_tol: float = 0.5            # m, "takeoff finished" band
    stale_timeout: float = 1.0      # s, pose older than this is stale
    hold_timeout: float = 3.0       # s in HOLD before starting SEARCH
    stop_speed: float = 0.25        # m/s, UGV counts as stopped below this
    stop_time: float = 2.0          # s the UGV must stay stopped before ASSIST
    assist_alt: float = 2.0         # m, descend to this over the UGV
    land_radius: float = 1.0        # m, must be this close horizontally to start landing


@dataclass
class Inputs:
    now: float                      # s, node clock
    pose_age: Optional[float]       # s since the UGV pose was stamped; None = never received
    uav_alt: float                  # m above ground
    horiz_dist: Optional[float]     # m, UAV to UGV; None if no valid pose
    ugv_speed: Optional[float]      # m/s; None if unknown
    disarmed: bool = False


class MissionStateMachine:
    def __init__(self, params: Params = None):
        self.p = params or Params()
        self.state = State.TAKEOFF
        self._entered = 0.0         # time current state was entered
        self._stopped_since: Optional[float] = None

    def _go(self, new: State, now: float):
        self.state, self._entered = new, now

    def pose_fresh(self, i: Inputs) -> bool:
        # Never act on an old pose: no pose, older than the timeout, or stamped in the future = stale.
        return i.pose_age is not None and 0.0 <= i.pose_age <= self.p.stale_timeout

    def update(self, i: Inputs) -> State:
        s, p, fresh = self.state, self.p, self.pose_fresh(i)

        # Track how long the UGV has been continuously stopped (only on fresh data).
        if fresh and i.ugv_speed is not None and i.ugv_speed < p.stop_speed:
            if self._stopped_since is None:
                self._stopped_since = i.now
        else:
            self._stopped_since = None
        stopped_for = 0.0 if self._stopped_since is None else i.now - self._stopped_since

        if s is State.TAKEOFF:
            if i.uav_alt >= p.hover_alt - p.alt_tol:
                self._go(State.TRACK if fresh else State.SEARCH, i.now)
        elif s is State.SEARCH:
            if fresh:
                self._go(State.TRACK, i.now)
        elif s is State.TRACK:
            if not fresh:
                self._go(State.HOLD, i.now)
            elif (stopped_for >= p.stop_time and i.horiz_dist is not None
                  and i.horiz_dist <= p.tolerance):
                self._go(State.ASSIST, i.now)
        elif s is State.HOLD:
            if fresh:
                self._go(State.TRACK, i.now)
            elif i.now - self._entered >= p.hold_timeout:
                self._go(State.SEARCH, i.now)
        elif s is State.ASSIST:
            if not fresh:
                self._go(State.HOLD, i.now)
            elif (i.uav_alt <= p.assist_alt + p.alt_tol and i.horiz_dist is not None
                  and i.horiz_dist <= p.land_radius):
                self._go(State.LAND, i.now)
        elif s is State.LAND:
            if i.disarmed:
                self._go(State.DONE, i.now)
        return self.state
