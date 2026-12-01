"""Tiny closed-loop simulator (kinematic UAV + UGV with noise, dropouts, latency) used to test the
whole tracker without ROS/PX4. Reproduces the evaluation measures from the brief."""
import math
import random
from collections import deque

from .csv_logger import CsvLogger
from .state_machine import Params, State
from .tracker_core import Gains, TrackerCore

# UGV route in local NED (north, east), metres.
DEFAULT_ROUTE = [(0.0, 0.0), (20.0, 0.0), (20.0, 15.0), (5.0, 15.0)]


def route_position(route, speed, t, t_start):
    """Position along the polyline after moving at `speed` since t_start; stops at the last point."""
    dist = max(0.0, t - t_start) * speed
    for (n0, e0), (n1, e1) in zip(route, route[1:]):
        seg = math.hypot(n1 - n0, e1 - e0)
        if dist <= seg:
            f = dist / seg
            return n0 + f * (n1 - n0), e0 + f * (e1 - e0)
        dist -= seg
    return route[-1]


def simulate(seed=0, route=DEFAULT_ROUTE, ugv_speed=1.0, ugv_start=5.0, noise=0.2, latency=0.0,
             dropouts=((20.0, 24.0), (45.0, 47.5)), uav_start=(-3.0, 2.0), dt=0.05, t_max=200.0,
             pose_rate=10.0, params=None, gains=None, csv_path=None, tau=0.4, arm_delay=2.0):
    rnd = random.Random(seed)
    params = params or Params()
    core = TrackerCore(params, gains or Gains())
    log = CsvLogger(csv_path) if csv_path else None

    n, e, d = uav_start[0], uav_start[1], 0.0     # UAV on the ground
    vn = ve = vd = 0.0
    armed, disarmed, landing = True, False, False
    queue = deque()                               # (deliver_time, stamp, n, e)
    next_pose, t = 0.0, 0.0
    rows = []

    while t < t_max:
        # UGV measurement (noisy, delayed, with dropouts)
        gn, ge = route_position(route, ugv_speed, t, ugv_start)
        if t >= next_pose:
            next_pose += 1.0 / pose_rate
            if not any(a <= t < b for a, b in dropouts):
                queue.append((t + latency, t, gn + rnd.gauss(0, noise), ge + rnd.gauss(0, noise)))
        while queue and queue[0][0] <= t:
            _, stamp, mn, me = queue.popleft()
            core.on_ugv_pose(stamp, mn, me)

        cmd = core.step(t, n, e, d, disarmed)

        # UAV dynamics: first-order velocity response; autopilot lands when asked.
        if t < arm_delay:
            cn = ce = cd = 0.0
        elif landing or cmd.request_land:
            landing, cn, ce, cd = True, 0.0, 0.0, 0.5
        else:
            cn, ce, cd = cmd.vn, cmd.ve, cmd.vd
        a = dt / tau
        vn += (cn - vn) * a
        ve += (ce - ve) * a
        vd += (cd - vd) * a
        n, e, d = n + vn * dt, e + ve * dt, min(0.0, d + vd * dt)
        if landing and d >= -0.02:
            disarmed = True

        true_dist = math.hypot(gn - n, ge - e)
        rows.append((t, cmd.state, true_dist, -d))
        if log:
            log.log(t, true_dist, cmd.state.name, -d, cmd.pose_age)
        if cmd.state is State.DONE:
            break
        t += dt
    if log:
        log.close()
    return rows, dropouts, params, (n - route[-1][0], e - route[-1][1]), disarmed


def metrics(rows, dropouts, params, disarmed):
    acq = next((t for t, s, dist, alt in rows if dist <= params.tolerance
                and alt >= params.hover_alt - params.alt_tol), None)
    track = [dist for t, s, dist, alt in rows if s is State.TRACK]
    rec = []
    for _, end in dropouts:
        back = next((t for t, s, dist, alt in rows if t >= end and s is State.TRACK), None)
        rec.append(None if back is None else back - end)
    return {
        "acquisition_s": acq,
        "mean_track_error_m": sum(track) / len(track) if track else None,
        "recovery_s": rec,
        "final_distance_m": rows[-1][2],
        "final_state": rows[-1][1].name,
        "disarmed": disarmed,
    }


if __name__ == "__main__":
    import argparse
    ap = argparse.ArgumentParser()
    ap.add_argument("--csv", default="mock_run.csv")
    ap.add_argument("--latency", type=float, default=0.0)
    ap.add_argument("--seed", type=int, default=0)
    a = ap.parse_args()
    rows, dr, p, _, dis = simulate(seed=a.seed, latency=a.latency, csv_path=a.csv)
    for k, v in metrics(rows, dr, p, dis).items():
        print("%-20s %s" % (k, v))
