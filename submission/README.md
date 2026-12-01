# UGV–UAV Tracking Challenge — Submission Support Pack

This pack supplies the design brief, debugging report, a simulator-independent state-machine reference, a ROS 2 launch parameter file and a test. It is a support package, not proof that the full autonomous mission has passed the challenge harness.

## Existing environment

The current development setup described during implementation:
- Docker containers: `px4-sitl` and `ros2-control`
- ROS 2 Jazzy
- PX4 SITL + Gazebo
- UGV Python simulator publishes `/ugv/pose` (`geometry_msgs/msg/PoseStamped`) and `/ugv/goal_reached` (`std_msgs/msg/Bool`)
- UAV controller publishes PX4 offboard setpoints
- `flight_commands_enabled` has deliberately remained `False`

A Gazebo GUI was opened in a separate temporary container. A static visual UGV model was spawned. A ROS-to-Gazebo bridge was attempted, but its final successful operation has not been confirmed. The visual rover must not be described as a physics-driven UGV.

## Contents

- `docs/uav_design.md` — Task A design, calculations, assumptions and checklists.
- `docs/debugging_notes.md` — Task C causes, fixes and evidence requirements.
- `ugv_uav_controller/mission_state_machine.py` — pure Python state-machine reference.
- `test/test_state_machine.py` — simulator-free unit tests.
- `launch/mission_parameters.yaml` — proposed mission parameters.

## Run unit tests

From the package root (or with `test` on `PYTHONPATH`):

```bash
python3 -m unittest discover -s test -v
```

The reference state machine uses monotonic receipt time for freshness. In a production tracker, also validate the ROS message source timestamp and clock domain.

## Integrate into ROS 2

The state-machine module is intentionally independent of rclpy and PX4 message types. Import it from the ROS 2 node, call `update()` from a timer, and publish the returned state/target. Keep callbacks short; do not invoke blocking services or shell commands inside callbacks.

Use the actual PX4 release's topic names and message versions from the installed interface package. Verify QoS endpoint compatibility with `ros2 topic info -v`.

## Safety and limitations

- No arming or real flight is enabled by this support pack.
- A setpoint publication is not proof PX4 accepted or executed it.
- Coordinate-frame and local-origin alignment must be demonstrated before flight-control commands are enabled.
- The visual UGV model is not a dynamic Gazebo vehicle.
- The assist/land/disarm sequence needs SITL verification against PX4 land detection and the evaluation's final-distance requirement.
- The 2 m tracking condition must be computed from synchronized, common-frame UAV and UGV positions and logged; merely publishing the UGV position is not sufficient.

## One design decision to improve

With more time, replace the preliminary battery endurance estimate with measured thrust-stand and power data for the final airframe, then optimize the battery/propeller combination against the measured mission power profile.
