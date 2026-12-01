# UAV design (Task A)

> DRAFT. Part numbers and datasheet values are typical for this class and must be replaced with the figures for the parts you actually choose. Check every number before you submit.

## Mission assumptions
- Downward camera payload: ~150 g (including mount)
- Total endurance: 20 min, including a 3 min hover-and-track phase
- Conditions: sea level, 25 °C, wind below 3 m/s, simulation world plus a realistic real-hardware design
- Role: search, track at 5 m altitude and within 2 m horizontally, assist and land beside a ground robot

## Selection
- **Frame:** X500-class carbon/glass-fibre quadrotor, 500 mm motor-to-motor. Why: matches the PX4 `x500` simulation model, so the real design and the simulated vehicle agree. It is stiff and has room for a camera mount. Rejected: a 250 mm racing frame (too little payload and endurance), a hexacopter (heavier, needs more power for a 3-min hover task).
- **Motors:** about 500 KV class, rated for 6S, max thrust at least 1.4 kg each. Why: a low KV with a large propeller gives better hover efficiency than a high KV with a small one.
- **Propellers:** 12 × 4.5 in. Why: large and low-pitch means efficient hover, which dominates this mission. Rejected: 10 in (about 20% worse hover efficiency).
- **ESCs:** 4 × 40 A (or one 4-in-1) with BLHeli_32 or DShot600. Why: peak draw about 25 A per motor, so 40 A gives 60% headroom. DShot gives digital throttle, so no analog calibration drift.
- **Battery:** 6S LiPo, 8000 mAh, at least 25C. Why: see the calculations, 6000 mAh was too tight.
- **Flight controller and firmware:** Pixhawk 6C-class running PX4, with GPS and a power module. Why: PX4 is what the simulation uses, and it supports offboard control from a companion computer over ROS 2 (uXRCE-DDS).

## Calculations

### Total take-off mass
| Item | Mass |
|---|---|
| Frame | 600 g |
| Motors (4×) | 380 g |
| Propellers (4×) | 72 g |
| ESCs (4×) | 112 g |
| Flight controller, GPS, power module | 120 g |
| Battery 6S 8000 mAh | 1030 g |
| Camera payload | 150 g |
| Wiring, connectors, misc | 80 g |
| **Total take-off mass** | **2544 g (2.54 kg)** |

### Thrust-to-weight ratio
Total max thrust = 4 × 1.4 kg = 5.6 kg.
TWR = 5.6 / 2.54 = **2.2**.
Hover throttle is about 2.54 / 5.6 ≈ 45%. A TWR of at least 2 leaves headroom for gusts and aggressive tracking.

### Endurance estimate
Assumptions:
1. Hover efficiency of 8 g/W for 12 in props at this loading (check against the motor/prop thrust-stand data).
2. Avionics and camera draw 15 W.
3. 80% of nominal battery energy is usable (20% reserve to protect cell life and allow a safe landing).
4. Nominal 3.7 V per cell, so 22.2 V for 6S.
5. Hover power is used for the whole flight, a conservative choice since forward flight is usually cheaper.
6. No wind, 25 °C.

Calculation:
- Electrical power = 2544 / 8 + 15 = 333 W
- Battery energy = 22.2 V × 8 Ah = 177.6 Wh; usable = 0.8 × 177.6 = 142.1 Wh
- Endurance = 142.1 / 333 = 0.427 h = **25.6 min** (target 20 min, a margin of about 28%)
- Average current = 333 / 22.2 = 15 A (about 1.9C), so a 25C battery (200 A) is far above what is needed. Peak draw of about 100 A is 12.5C.

Sensitivity: at 7 g/W, power is 378 W and endurance is 22.5 min. At 6 g/W it is 19.4 min (fails). So the design holds with a moderate loss of efficiency, but the efficiency value must be checked on real thrust data. A 6000 mAh pack saves 250 g but gave only about 21 min in the nominal case, with too little margin, which is why 8000 mAh was chosen.

## Pre-flight and assembly checklist
Work with **propellers off** until the final flight step.

### Wiring order
1. Mount the frame, motors and ESCs. Check motor order and direction against the PX4 quadrotor X layout (1 front-right CCW, 2 rear-left CCW, 3 front-left CW, 4 rear-right CW).
2. Connect the ESC signal wires to the flight controller outputs 1 to 4 in that order, and the ESC power to the distribution board.
3. Connect the power module to the flight controller, then GPS, telemetry, receiver and companion computer.
4. Check polarity and look for shorts with a multimeter before connecting the battery.
5. Connect the battery last, using a smoke stopper or current-limited supply for the first power-up.

### ESC calibration
1. Props off, battery disconnected.
2. If using DShot, no throttle-range calibration is needed; confirm the protocol in the PX4 parameters and the ESC configuration tool.
3. If using PWM ESCs, run the PX4 ESC calibration routine (props off, battery in only when prompted).
4. Check that all four motors start at the same throttle and spin at the same speed at the same command.

### Props-off bench test
1. With props off, arm and spin each motor individually from the ground-control actuator test.
2. Confirm the motor number matches the position, and the spin direction matches the layout.
3. Check the motors respond identically, with no stutter or desync.
4. Tilt the airframe by hand and check that the motors respond in the correct direction.
5. Confirm failsafes (radio loss, low battery) behave as set.

### Centre of gravity check
1. Fit the battery and camera in their final positions.
2. Balance the frame on a fingertip or string at the centre plate.
3. Move the battery until the frame sits level, with the centre of gravity within about 5 mm of the geometric centre.
4. Check the gimbal or camera mount is firm and the cable can't foul a motor or propeller.
