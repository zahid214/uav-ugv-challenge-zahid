#!/usr/bin/env bash
# Run on the WSL host. Prints what the tracker needs to know about your simulator stack.
C=ros2-control
S="source /opt/ros/humble/setup.bash 2>/dev/null; source /opt/px4_ros2/install/setup.bash 2>/dev/null"
echo "== mounts =="; docker inspect $C --format '{{json .Mounts}}'
echo "== ros distro =="; docker exec $C bash -lc "$S; echo \$ROS_DISTRO; which ros2 colcon"
echo "== topics =="; docker exec $C bash -lc "$S; timeout 15 ros2 topic list"
echo "== px4_msgs present =="; docker exec $C bash -lc "$S; ros2 interface list | grep -c px4_msgs"
echo "== local position (QoS + one sample) =="
docker exec $C bash -lc "$S; ros2 topic info /fmu/out/vehicle_local_position -v | head -30; timeout 10 ros2 topic echo /fmu/out/vehicle_local_position --once --qos-reliability best_effort | head -20"
echo "== px4 log tail =="; docker exec px4-sitl bash -lc "tail -n 15 /tmp/px4.log"
