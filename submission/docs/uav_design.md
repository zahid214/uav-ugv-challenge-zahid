# UAV Design Brief — UGV Tracking Challenge

## 1. Proposed platform

| Component | Proposed selection | Rationale |
|---|---|---|
| Frame | 500 mm carbon-fibre X quadrotor | Room for 12-inch propellers, camera and vibration isolation |
| Motors | 4 × 3508, approximately 700 KV | Lower-KV motors suit larger propellers and efficient 6S operation |
| Propellers | 12 × 4.5 in, matched CW/CCW set | Efficient lift at moderate RPM; verify motor/propeller compatibility |
| ESCs | 4 × 40 A ESCs, 6S-rated | Current headroom; firmware and calibration must match the motors |
| Battery | 6S LiPo, 8,000 mAh, high-discharge pack | Energy reserve for the 20-minute target |
| Flight controller | Pixhawk 6C or equivalent PX4-supported controller | PX4 support, IMU redundancy and established ROS 2/PX4 ecosystem |
| Camera | Downward-facing camera, 150 g | Required payload; mount on vibration-isolated plate |
| Positioning | GNSS/compass outdoors; simulator local pose in SITL | Consistent world-frame estimate is essential for following |
| Power | Properly rated power module, regulated 5 V rails | Separate clean power for flight controller and payload |

This is a preliminary engineering selection, not a validated bill of materials. Before purchase or flight, use the selected motor manufacturer's thrust/current tables for the exact battery voltage and propeller. Confirm frame clearance, ESC current, connector ratings and propeller RPM limits.

## 2. Mass budget and thrust-to-weight ratio

Planning mass budget (assumptions):

| Item | Mass |
|---|---:|
| Frame, landing gear and fasteners | 450 g |
| 4 motors | 280 g |
| 4 ESCs and power distribution | 160 g |
| Flight controller, GNSS and telemetry | 120 g |
| 6S 8 Ah battery | 1,000 g |
| Downward camera and mount | 200 g |
| Wiring, vibration isolation and margin | 190 g |
| **Estimated take-off mass** | **2,400 g** |

Required hover thrust per motor:

\[
T_{hover,motor} = \frac{2.4\ kg \times 9.81\ m/s^2}{4}
= 5.89\ N \approx 600\ gf
\]

Assume a conservative measured maximum static thrust of 1.30 kgf per motor with the exact 6S/12×4.5 setup. Total maximum thrust is 5.20 kgf.

\[
TWR = \frac{5.20}{2.40} = 2.17:1
\]

A 2.17:1 estimated thrust-to-weight ratio provides control margin, but the assumed 1.30 kgf/motor must be confirmed on a secured thrust stand. If measured maximum thrust is lower, reduce mass or select a verified motor/propeller combination. Do not infer thrust from KV alone.

## 3. Endurance estimate

Battery nominal energy:

\[
E = 22.2\ V \times 8.0\ Ah = 177.6\ Wh
\]

Use only 80% of nominal capacity to preserve a landing reserve:

\[
E_{usable} = 177.6 \times 0.80 = 142.1\ Wh
\]

For a conservative planning average electrical load of 300 W (including propulsion, avionics and camera):

\[
t = \frac{142.1\ Wh}{300\ W} = 0.474\ h = 28.4\ min
\]

This is an energy-budget estimate, not a flight-time guarantee. To achieve the requested 20 minutes, measured average power must remain at or below:

\[
P_{max,20min} = \frac{142.1\ Wh}{1/3\ h} = 426\ W
\]

The 3-minute hover-and-track phase is included within the 20-minute mission budget, not added afterward. Validate the full mission profile with a restrained bench current test followed by supervised, legal flight testing. Wind, temperature, battery ageing, propeller efficiency and manoeuvres reduce endurance.

## 4. Assembly and pre-flight checklist

### Assembly order
- [ ] Inspect frame arms, fasteners and motor mounts; use thread-locker where appropriate.
- [ ] Install motors and verify that each motor's rotation direction matches the PX4 airframe configuration.
- [ ] Mount ESCs with adequate cooling and secure wiring away from propellers.
- [ ] Connect ESC power leads to the power distribution system with correct polarity.
- [ ] Connect ESC signal/telemetry leads to the flight controller outputs specified by the PX4 airframe configuration.
- [ ] Install the power module and verify voltage/current sensing calibration.
- [ ] Mount the flight controller near the centre of gravity with the arrow aligned to the vehicle forward axis.
- [ ] Install GNSS/compass away from high-current wiring and magnetic interference.
- [ ] Install camera facing down; secure its cable and verify it does not obstruct propellers.
- [ ] Check centre of gravity in all axes with the battery and camera installed.

### Props-off electrical and software checks
- [ ] Remove all propellers before powering the aircraft for bench checks.
- [ ] Verify polarity and continuity before connecting the battery.
- [ ] Confirm regulated voltage rails and flight-controller power.
- [ ] Calibrate radio/joystick inputs and sensors as applicable.
- [ ] Calibrate ESCs only using the ESC manufacturer's and PX4's supported procedure.
- [ ] Verify motor numbering and spin direction using the PX4 actuator test with propellers removed.
- [ ] Verify arming checks, failsafe actions, geofence and manual disarm.
- [ ] Verify GNSS, compass, battery monitoring and telemetry.
- [ ] Check camera image orientation and vibration isolation.
- [ ] Confirm no loose hardware, damaged propellers or exposed conductors.

### Before any flight
- [ ] Refit only undamaged, correctly oriented propellers after all props-off checks.
- [ ] Confirm mass and centre of gravity with the final payload.
- [ ] Confirm battery health, cell balance and secure retention.
- [ ] Conduct a controlled hover test in an approved area with a competent pilot and safety observer.
- [ ] Stop testing if vibration, motor heating, current draw or control response is abnormal.

## 5. Design trade-off

With more time, I would replace the preliminary endurance estimate with measured current-versus-thrust data for the exact motor, propeller and battery combination, then optimize propeller diameter and battery capacity against the real 2.4 kg take-off mass. The largest uncertainty is not the arithmetic; it is the assumed 300 W average power and motor thrust figure.
