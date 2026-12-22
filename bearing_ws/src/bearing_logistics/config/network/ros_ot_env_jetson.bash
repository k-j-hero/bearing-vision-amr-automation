#!/usr/bin/env bash
# Isolated OT ROS 2 env for ② Jetson <-> ③ Master RPi5 (135) over USB-C (192.168.55.1 <-> 192.168.55.100)
# Does NOT modify ~/part-a-20261212/jetson.bash!
source /opt/ros/humble/setup.bash
source "$HOME/part-a-20261212/bearing_ws/install/local_setup.bash"
source "$HOME/part-a-20261212/vision.bash"
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export ROS_DOMAIN_ID=42
export ROS_LOCALHOST_ONLY=0
export CYCLONEDDS_URI="file://$HOME/so101_staging/20261222/cyclonedds_jetson.xml"
