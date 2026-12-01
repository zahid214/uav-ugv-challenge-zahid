from uav_tracker.state_machine import MissionStateMachine, State, Inputs, Params


def inp(now, age=0.1, alt=5.0, dist=1.0, speed=1.0, disarmed=False):
    return Inputs(now=now, pose_age=age, uav_alt=alt, horiz_dist=dist, ugv_speed=speed, disarmed=disarmed)


def make(state=State.TRACK):
    sm = MissionStateMachine(Params())
    sm.state = state
    return sm


def test_starts_in_takeoff_and_waits_for_altitude():
    sm = MissionStateMachine()
    assert sm.update(inp(0, alt=1.0)) is State.TAKEOFF


def test_takeoff_to_search_without_pose_and_to_track_with_pose():
    sm = MissionStateMachine()
    assert sm.update(inp(1, age=None, alt=5.0)) is State.SEARCH
    sm = MissionStateMachine()
    assert sm.update(inp(1, age=0.1, alt=5.0)) is State.TRACK


def test_search_to_track_when_pose_arrives():
    sm = make(State.SEARCH)
    assert sm.update(inp(0, age=None)) is State.SEARCH
    assert sm.update(inp(1, age=0.1)) is State.TRACK


def test_stale_pose_over_one_second_triggers_hold():
    sm = make()
    assert sm.update(inp(0, age=0.9)) is State.TRACK
    assert sm.update(inp(1, age=1.2)) is State.HOLD


def test_future_timestamp_is_treated_as_stale():
    sm = make()
    assert sm.update(inp(0, age=-0.5)) is State.HOLD


def test_hold_returns_to_track_when_pose_returns():
    sm = make(State.HOLD)
    assert sm.update(inp(1, age=0.1)) is State.TRACK


def test_hold_goes_to_search_after_timeout():
    sm = make()
    sm.update(inp(0, age=2.0))               # -> HOLD at t=0
    assert sm.update(inp(2, age=3.0)) is State.HOLD
    assert sm.update(inp(3.1, age=4.0)) is State.SEARCH


def test_stopped_ugv_triggers_assist_only_after_stop_time():
    sm = make()
    assert sm.update(inp(0, speed=0.0)) is State.TRACK
    assert sm.update(inp(1, speed=0.0)) is State.TRACK
    assert sm.update(inp(2, speed=0.0)) is State.ASSIST          # stop_time = 2 s


def test_moving_again_resets_stop_timer():
    sm = make()
    sm.update(inp(0, speed=0.0))
    sm.update(inp(1.5, speed=1.0))           # moved: timer resets
    assert sm.update(inp(3, speed=0.0)) is State.TRACK


def test_assist_to_land_when_low_and_close():
    sm = make(State.ASSIST)
    assert sm.update(inp(0, alt=4.0, dist=0.5)) is State.ASSIST
    assert sm.update(inp(1, alt=2.0, dist=2.0)) is State.ASSIST
    assert sm.update(inp(2, alt=2.0, dist=0.5)) is State.LAND


def test_land_to_done_on_disarm_only():
    sm = make(State.LAND)
    assert sm.update(inp(0, alt=0.0)) is State.LAND
    assert sm.update(inp(1, alt=0.0, disarmed=True)) is State.DONE


def test_done_is_terminal():
    sm = make(State.DONE)
    assert sm.update(inp(0, age=None)) is State.DONE


def test_assist_needs_uav_within_tolerance():
    sm = make()
    sm.update(inp(0, speed=0.0, dist=5.0))
    assert sm.update(inp(3, speed=0.0, dist=5.0)) is State.TRACK   # stopped but UAV too far
    assert sm.update(inp(4, speed=0.0, dist=1.0)) is State.ASSIST
