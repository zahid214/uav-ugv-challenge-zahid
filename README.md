# UAV-UGV tracking challenge: solution

Package: `ros2_ws/src/uav_tracker`. A ROS-free core (`tracker_core.py`, `state_machine.py`, `estimator.py`,
`controller.py`) holds all decisions; `tracker_node.py` is a thin rclpy wrapper that streams PX4 offboard
velocity setpoints from a 20 Hz timer (so the heartbeat is never blocked) and writes the CSV log.

## State machine
TAKEOFF -> SEARCH or TRACK -> (TRACK <-> HOLD) -> ASSIST -> LAND -> DONE.
- Pose is stale if missing, older than `stale_timeout` (1 s) by its MESSAGE timestamp, or stamped in the future. Stale = never acted on.
- HOLD on dropout (zero horizontal velocity); back to TRACK as soon as a fresh pose arrives; SEARCH (outward spiral) after `hold_timeout`.
- ASSIST when the UGV is stopped (least-squares speed < `stop_speed` for `stop_time`) and the UAV is within `tolerance`; descends to `assist_alt` over it.
- LAND beside the UGV (0.8 m offset), then the autopilot land command; DONE only when disarmed.

## Run without ROS (unit tests + closed-loop mock mission)
    scripts/run_mock.sh

## Run in the simulator
    colcon build --packages-select uav_tracker && source install/setup.bash
    ros2 launch uav_tracker mission.launch.py hover_alt:=5.0 tolerance:=2.0 csv_path:=/work/tracking_log.csv
Parameters: `ugv_pose_topic`, `ugv_frame` (enu|ned), `uav_spawn_x/y` (world ENU), see `tracker_node.py`.

## CSV
`time_s,horizontal_distance_m,state,uav_alt_m,pose_age_s`

## Design decision I would change with more time
Replace the proportional controller + alpha-beta filter with a constant-velocity Kalman filter that carries
covariance, so SEARCH can be seeded with an uncertainty ellipse and a delayed pose (e.g. 300 ms) is
compensated by predicting forward from the measurement time rather than just limiting extrapolation.
