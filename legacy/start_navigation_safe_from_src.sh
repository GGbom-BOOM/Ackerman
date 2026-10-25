#!/usr/bin/env bash
set -e
source /opt/ros/noetic/setup.bash
source "$HOME/tarkbot_ws/devel/setup.bash"
export ROS_IP=$(ip -4 -o addr show wlan0 | awk '{print $4}' | cut -d/ -f1)
export ROS_MASTER_URI="http://${ROS_IP}:11311"
MAP="${1:-$HOME/tarkbot_ws/src/tarkbot_navigation/maps/tarkbot_map.yaml}"
shift || true
exec roslaunch tarkbot_navigation real_navigation_safe.launch map:="$MAP" "$@"
