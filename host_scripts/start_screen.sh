#!/usr/bin/env bash
set -e
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source /opt/ros/noetic/setup.bash
source "$ROOT/devel/setup.bash"

export ROS_IP=$(ip -4 -o addr show wlan0 | awk '{print $4}' | cut -d/ -f1)
export ROS_MASTER_URI="http://${ROS_IP}:11311"

if [ "${1:-}" = "p0" ] || [ "${1:-}" = "n0" ] || [ "${1:-}" = "n0n1" ]; then
  shift
fi

PORT="${1:-/dev/tjc_screen}"
case "$PORT" in
  /dev/*) shift || true ;;
  *) PORT=/dev/tjc_screen ;;
esac

exec roslaunch tjc_map_bridge tjc_map_bridge.launch \
  port:="$PORT" "$@"
