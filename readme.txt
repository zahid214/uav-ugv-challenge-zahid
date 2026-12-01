Simulation environment
PX4 SITL, Gazebo, ROS 2 and the communication bridge.

UGV simulation
Create a ground robot, waypoint route, motion controller and pose publisher with noise and dropouts.

UAV simulation
Create the PX4-controlled drone, maintain 5 m altitude and connect it to ROS 2.

Autonomous tracking
Implement SEARCH, TRACK, HOLD, ASSIST and LAND states.

Testing and submission
Test tracking accuracy, stale-pose handling, landing, logs and demonstration recording.



####run docker container
sudo docker run -it --rm \
  --name px4-sitl \
  -e PX4_SIM_MODEL=gz_x500 \
  -e PX4_GZ_WORLD=default \
  -e HEADLESS=1 \
  -w /opt/px4-gazebo \
  --entrypoint /opt/px4-gazebo/bin/px4-entrypoint.sh \
  px4io/px4-sitl-gazebo-ros2:latest \
  -s etc/init.d-posix/rcS

####Start the UAV simulation
sudo docker exec -it px4-sitl \
  /opt/px4-gazebo/bin/px4-entrypoint.sh \
  -s etc/init.d-posix/rcS


#### stop any docker container
sudo docker stop welcome-to-docker

####Start the Micro XRCE-DDS Agent
sudo docker exec -it px4-sitl bash

####Connect PX4 to the agent
uxrce_dds_client stop

####Check container status
sudo docker ps