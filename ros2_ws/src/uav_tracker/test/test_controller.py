import math
from uav_tracker.controller import horizontal_velocity, vertical_velocity, SpiralSearch
from uav_tracker.frames import enu_to_ned, ned_to_enu


def test_enu_ned_roundtrip_and_axes():
    # 3 m east, 5 m north, 2 m up  ->  NED: north 5, east 3, down -2
    assert enu_to_ned(3, 5, 2) == (5, 3, -2)
    assert ned_to_enu(*enu_to_ned(3, 5, 2)) == (3, 5, 2)


def test_horizontal_velocity_points_at_target_and_is_limited():
    vn, ve = horizontal_velocity(10.0, 0.0, kp=1.0, vmax=4.0)
    assert (round(vn, 6), ve) == (4.0, 0.0)
    vn, ve = horizontal_velocity(1.0, 0.0, kp=1.0, vmax=4.0)
    assert vn == 1.0


def test_altitude_sign_convention():
    # Below target: must climb, i.e. NEGATIVE vd in NED.
    assert vertical_velocity(2.0, 5.0, 1.0, 1.5, 0.7) == -1.5
    # Above target: descend, POSITIVE vd, limited to the descent cap.
    assert vertical_velocity(8.0, 5.0, 1.0, 1.5, 0.7) == 0.7


def test_spiral_grows_outward():
    s = SpiralSearch(speed=3.0, growth=0.5, r_max=10.0)
    s.reset(0.0, 0.0)
    r = [math.hypot(*s.step(0.1)) for _ in range(100)]
    assert r[-1] > r[0] and max(r) <= 10.0 + 1e-9
