import math
from uav_tracker.state_machine import State
from uav_tracker.tracker_core import TrackerCore


def test_takeoff_climbs_with_negative_vd():
    c = TrackerCore()
    cmd = c.step(0.0, 0.0, 0.0, 0.0)
    assert cmd.state is State.TAKEOFF and cmd.vd < 0 and cmd.vn == cmd.ve == 0.0


def test_rejects_nan_old_and_duplicate_poses():
    c = TrackerCore()
    assert c.on_ugv_pose(1.0, 1.0, 1.0)
    assert not c.on_ugv_pose(float("nan"), 1.0, 1.0)
    assert not c.on_ugv_pose(2.0, float("inf"), 1.0)
    assert not c.on_ugv_pose(1.0, 2.0, 2.0)      # duplicate stamp
    assert not c.on_ugv_pose(0.5, 2.0, 2.0)      # older than the last accepted pose


def test_stale_pose_means_hold_with_zero_horizontal_velocity():
    c = TrackerCore()
    c.sm.state = State.TRACK
    c.on_ugv_pose(0.0, 10.0, 0.0)
    cmd = c.step(0.5, 0.0, 0.0, -5.0)
    assert cmd.state is State.TRACK and cmd.vn > 0       # fresh: chases the UGV to the north
    cmd = c.step(1.6, 0.0, 0.0, -5.0)                    # pose now 1.6 s old
    assert cmd.state is State.HOLD and cmd.vn == 0.0 and cmd.ve == 0.0


def test_old_pose_is_never_acted_on():
    c = TrackerCore()
    c.sm.state = State.SEARCH
    c.on_ugv_pose(0.0, 5.0, 5.0)
    assert c.step(30.0, 0.0, 0.0, -5.0).state is State.SEARCH    # 30 s old: ignored
