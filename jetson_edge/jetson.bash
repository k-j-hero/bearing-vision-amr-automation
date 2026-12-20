# ROS + isolated vision tools, explicit USB participant selection in hil.py.
source /opt/ros/humble/setup.bash
source "$HOME/part-a-20261212/bearing_ws/install/local_setup.bash"
source "$HOME/part-a-20261212/vision.bash"
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export ROS_DOMAIN_ID="$(python -c 'from bearing_workcell.settings import NET;print(NET["ros_domain_id"])')"
export ROS_LOCALHOST_ONLY=1
unset CYCLONEDDS_URI
