import pytest
from uav_tracker.mock_sim import simulate, metrics


@pytest.mark.parametrize("seed,latency", [(0, 0.0), (1, 0.0), (2, 0.3)])
def test_full_mission_meets_brief_thresholds(seed, latency):
    rows, drops, params, _, disarmed = simulate(seed=seed, latency=latency)
    m = metrics(rows, drops, params, disarmed)
    assert m["acquisition_s"] is not None and m["acquisition_s"] < 15
    assert m["mean_track_error_m"] < 2.0
    assert all(r is not None and r <= 5.0 for r in m["recovery_s"])   # resumes within 5 s
    assert m["final_distance_m"] <= 1.5 and m["disarmed"] and m["final_state"] == "DONE"


def test_hold_entered_during_dropout():
    rows, drops, params, _, _ = simulate(seed=0)
    from uav_tracker.state_machine import State
    assert any(s is State.HOLD for t, s, d, a in rows if 22.0 < t < 24.0)
