# Task C — Debugging Notes and Verification Plan

This document records the four planted-bug classes named in the challenge brief. A diagnosis must be confirmed against the actual starter source and runtime messages before being claimed as a confirmed bug.

## 1. NED/ENU frame mismatch

**Symptom:** The UAV target is mirrored, rotated, or offset relative to the UGV route.

**Cause:** ROS/Gazebo commonly uses ENU (x east, y north, z up), while PX4 local position/setpoints use NED (x north, y east, z down), depending on the bridge and topic contract. Treating the same numeric x/y/z values as interchangeable causes frame errors.

**Fix:** Define one explicit world-frame contract. Convert positions and orientations at the interface, not ad hoc in the control loop. For a pure ENU-to-NED vector conversion:
- north = ENU y
- east = ENU x
- down = -ENU z

Confirm yaw convention and origin alignment separately; axis swapping alone does not align different origins.

**Confirmation:** Publish known test points on each axis and verify the transformed values. Compare UGV and UAV positions in a shared frame before enabling control. The existing UGV publisher labels its frame `map_ned`, but that label alone does not prove its coordinates align with PX4 local NED.

## 2. Altitude sign error

**Symptom:** A target intended to be 5 m above ground commands a descent or a point below the ground.

**Cause:** In NED, down is positive; PX4 local position/setpoint z is generally negative for altitude above the local origin. In ENU, up is positive.

**Fix:** Keep altitude represented in a named frame and convert once at the PX4 boundary. For a vehicle 5 m above the local NED origin, the z setpoint is approximately -5 m, subject to the actual origin and terrain reference.

**Confirmation:** In SITL, inspect local position and target together. Confirm that a commanded -5 m NED setpoint means 5 m above the origin. Never infer the correct sign from a variable called `altitude` without checking its frame.

## 3. Stale UGV pose

**Symptom:** UAV keeps following a frozen or delayed UGV coordinate during a dropout.

**Cause:** Callback stores a pose but the control loop does not check the age of the message timestamp, or uses receipt time as if it were source time.

**Fix:** Track both source timestamp and local receipt time. Reject non-monotonic timestamps. Enter HOLD when pose age exceeds 1.0 s; do not use the stale target for movement. Resume TRACK only after a fresh, valid pose returns. SEARCH behavior should be bounded and should not integrate indefinitely.

**Confirmation:** Inject a controlled dropout longer than 1 s and verify the state changes to HOLD, then SEARCH according to the specified policy. Restore messages and verify TRACK resumes within 5 s. Record state transitions and pose age.

## 4. QoS mismatch

**Symptom:** Subscriber never receives UGV or PX4 messages even though the publisher is active.

**Cause:** ROS 2 QoS incompatibility, such as a BEST_EFFORT publisher with a RELIABLE-only subscriber, or transient-local/volatile durability mismatch.

**Fix:** Inspect the actual endpoint QoS with `ros2 topic info -v`. Select compatible reliability and durability. Sensor streams often use BEST_EFFORT; command/status topics may use RELIABLE or PX4-defined QoS. Do not apply one profile indiscriminately to all topics.

**Confirmation:** Check publisher and subscriber endpoint QoS, then verify callbacks receive messages. Use `ros2 topic hz` and `ros2 topic echo` as supporting checks.

## Verification record

| Bug class | Required evidence | Current status |
|---|---|---|
| NED/ENU mismatch | Known-axis transform and shared-origin test | Not verified |
| Altitude sign | PX4 local position vs target in SITL | Not verified |
| Stale pose | Injected dropout and state-transition log | Not verified |
| QoS mismatch | `ros2 topic info -v` and callback receipt | Not verified |

Do not state that a bug was fixed or confirmed unless the corresponding evidence is captured.
