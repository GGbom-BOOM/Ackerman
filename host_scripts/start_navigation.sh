#!/usr/bin/env bash
set -e
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source /opt/ros/noetic/setup.bash
source "$ROOT/devel/setup.bash"

MAP="${1:-$ROOT/src/tarkbot_navigation/maps/tarkbot_map.yaml}"
shift || true
export ROS_IP=$(ip -4 -o addr show wlan0 | awk '{print $4}' | cut -d/ -f1)
export ROS_MASTER_URI="http://${ROS_IP}:11311"
exec roslaunch tarkbot_navigation real_navigation.launch map:="$MAP" "$@"
