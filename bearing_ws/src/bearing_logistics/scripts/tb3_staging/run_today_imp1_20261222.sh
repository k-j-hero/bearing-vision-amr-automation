#!/usr/bin/env bash
set -e
pkill -9 -f "[t]oday_imp1_verify|[t]oday_exact_verify|[a]ruco_dock_detector_node|[t]wist_mux_node|[c]amera_node|[t]urtlebot3_ros|[l]d08_driver|[r]obot_state_publisher" 2>/dev/null || true
sleep 0.4

source /opt/ros/humble/setup.bash
source ~/turtlebot3_ws/install/setup.bash
source ~/bearing_tb3/bearing_ws/install/setup.bash

export TURTLEBOT3_MODEL=waffle_pi
export LDS_MODEL=LDS-02
export ROS_DOMAIN_ID=99
export ROS_LOCALHOST_ONLY=1
CALIB=~/bearing_tb3/bearing_ws/src/bearing_logistics/config/tb3_front_camera_calib.yaml

cleanup() {
  echo "=== CLEANUP ==="
  pkill -15 -f "[t]oday_imp1_verify|[a]ruco_dock_detector_node|[t]wist_mux_node|[c]amera_node|[t]urtlebot3_ros|[l]d08_driver|[r]obot_state_publisher" 2>/dev/null || true
  sleep 0.6
  pkill -9 -f "[t]oday_imp1_verify|[a]ruco_dock_detector_node|[t]wist_mux_node|[c]amera_node|[t]urtlebot3_ros|[l]d08_driver|[r]obot_state_publisher" 2>/dev/null || true
  rm -f /tmp/tb3_i1.log /tmp/cam_i1.log /tmp/det_i1.log /tmp/mux_i1.log
}
trap cleanup EXIT

ros2 launch turtlebot3_bringup robot.launch.py >/tmp/tb3_i1.log 2>&1 &
ros2 run camera_ros camera_node --ros-args -p width:=640 -p height:=480 >/tmp/cam_i1.log 2>&1 &
ros2 run bearing_logistics aruco_dock_detector_node.py --ros-args \
  -p image_topic:=/camera/image_raw \
  -p camera_info_topic:=/camera/camera_info \
  -p calibration_yaml:=$CALIB \
  -p marker_id:=10 \
  -p marker_size_m:=0.050 \
  -p target_dx_m:=0.19808 >/tmp/det_i1.log 2>&1 &
ros2 run bearing_logistics twist_mux_node.py >/tmp/mux_i1.log 2>&1 &

sleep 2.0
python3 -u ~/bearing_tb3/today_imp1_20261222.py
