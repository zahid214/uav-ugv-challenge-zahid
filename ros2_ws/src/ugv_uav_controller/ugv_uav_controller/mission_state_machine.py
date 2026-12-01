"""Simulator-independent UGV/UAV mission state machine.

This module decides mission state and a desired relative target only.
It does not command PX4, arm, take off, land, or disarm.
"""
from dataclasses import dataclass
from enum import Enum
import math


class MissionState(str, Enum):
    SEARCH = "SEARCH"
    TRACK = "TRACK"
    HOLD = "HOLD"
    ASSIST = "ASSIST"
    LAND = "LAND"
    DONE = "DONE"


@dataclass
class MissionOutput:
    state: MissionState
    target_x: float
    target_y: float
    target_z_ned: float
    pose_age: float


class MissionStateMachine:
    def __init__(self, hover_altitude_m=5.0, horizontal_offset_m=1.0,
                 tolerance_m=2.0, stale_after_s=1.0, search_after_s=2.0):
        if hover_altitude_m <= 0 or tolerance_m <= 0 or stale_after_s <= 0:
            raise ValueError("altitude, tolerance and stale threshold must be positive")
        self.altitude = float(hover_altitude_m)
        self.offset = float(horizontal_offset_m)
        self.tolerance = float(tolerance_m)
        self.stale_after = float(stale_after_s)
        self.search_after = float(search_after_s)
        self.last_pose = None
        self.last_receipt = None
        self.goal_reached = False
        self.state = MissionState.SEARCH
        self.hold_xy = (0.0, 0.0)
        self.search_phase = 0.0

    def pose_update(self, x, y, receipt_time):
        if not all(math.isfinite(v) for v in (x, y, receipt_time)):
            return False
        if self.last_receipt is not None and receipt_time < self.last_receipt:
            return False
        self.last_pose = (float(x), float(y))
        self.last_receipt = float(receipt_time)
        return True

    def set_goal_reached(self, reached):
        self.goal_reached = bool(reached)

    def update(self, now, uav_xy=(0.0, 0.0)):
        if not math.isfinite(now):
            raise ValueError("now must be finite")
        age = math.inf if self.last_receipt is None else max(0.0, now - self.last_receipt)
        fresh = self.last_pose is not None and age <= self.stale_after

        if self.goal_reached and fresh:
            self.state = MissionState.ASSIST
            gx, gy = self.last_pose
            # Stage at a bounded offset; landing itself is handled by a separately
            # validated PX4 landing controller, not by this state machine.
            tx, ty = gx + self.offset, gy
        elif fresh:
            self.state = MissionState.TRACK
            gx, gy = self.last_pose
            tx, ty = gx + self.offset, gy
        else:
            if self.state in (MissionState.TRACK, MissionState.ASSIST):
                self.hold_xy = (float(uav_xy[0]), float(uav_xy[1]))
                self.state = MissionState.HOLD
            if self.last_receipt is not None and age > self.stale_after + self.search_after:
                self.state = MissionState.SEARCH
            if self.state == MissionState.SEARCH:
                self.search_phase += 0.1
                tx = self.hold_xy[0] + 1.5 * math.cos(self.search_phase)
                ty = self.hold_xy[1] + 1.5 * math.sin(self.search_phase)
            else:
                tx, ty = self.hold_xy

        # NED convention: negative z is above the local origin.
        tz = -self.altitude
        return MissionOutput(self.state, tx, ty, tz, age)
