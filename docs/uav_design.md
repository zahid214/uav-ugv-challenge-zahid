UAV Design – Platform Configuration

1. UAV Configuration
The proposed UAV platform is an X500-class quadcopter with a 500 mm frame. It is designed to carry the supplied camera payload while providing sufficient flight capability for the UAV–UGV tracking mission.

2. Component Selection and Mass Budget
Item	                Choice	                                 Mass
Frame	                X500-class, 500 mm	                     600 g
Motors	                Approximately 500 KV, 6S class (4×)	     380 g
Propellers	            12×4.5 (4×)	                             72 g
ESCs	                40 A (4×)	                             112 g
Flight controller, GPS, power module	Pixhawk-class, PX4	     120 g
Battery	6S              6000 mAh, 25C or better	                 780 g
Camera                  payload	Given	                         150 g
Wiring and miscellaneous	Wiring and mounting hardware	     80 g
Take-off mass	        Total estimated mass	           2,294 g (2.294 kg)

3. Mass Calculation
The estimated take-off mass is calculated as:
𝑀ass 𝑡𝑜𝑡𝑎𝑙 = 600 + 380 + 72 + 112 + 120 + 780 + 150 + 80
𝑀ass 𝑡𝑜𝑡𝑎𝑙 = 2294g = 2.294kg
The estimated take-off mass is approximately 2.29 kg.

4. Flight Platforms
The quadcopter configuration uses four motors and four electronic speed controllers (ESCs). The selected 6S battery supplies power to the propulsion system and onboard electronics.
The Pixhawk-class flight controller runs PX4 firmware and provides flight stabilization, navigation and vehicle control.
The camera payload is used as the visual sensing component for the UGV tracking mission.

5. Design Considerations
The following factors must be evaluated before flight:
Total take-off mass and payload capacity.
Motor and propeller thrust capability.
Thrust-to-weight ratio.
Battery discharge capability.
Expected flight endurance.
Payload mounting and centre of gravity.
Flight stability and vibration isolation.
Camera field of view and target visibility.

6. Verification
The final platform configuration should be verified using manufacturer motor and propeller thrust data, battery specifications and PX4 SITL simulation.
The selected components must be checked to ensure that the UAV can safely carry the estimated 2.294 kg take-off mass.