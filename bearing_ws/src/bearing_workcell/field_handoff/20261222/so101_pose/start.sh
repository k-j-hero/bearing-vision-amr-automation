#!/usr/bin/env bash
# Part A: pass SO-101 joint ticks from the Jetson on to the Gazebo laptop. Sends nothing to any robot.
# Stop: docker exec bearing_rpi_master pkill -f 'python3 -u - --udp 192.168.55.100:5101'
cd "$(dirname "$0")" || exit 1
if ss -lun | grep -q '192.168.55.100:5101 '; then echo "already running"; exit 0; fi
nohup docker exec -i bearing_rpi_master bash -c 'source /opt/ros/humble/setup.bash; exec python3 -u - --udp 192.168.55.100:5101' < joint_relay.py > relay.log 2>&1 &
sleep 4
ss -lun | grep -q '192.168.55.100:5101 ' && echo "running" || { echo "failed"; tail -5 relay.log; }
