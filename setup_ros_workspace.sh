#!/usr/bin/env bash
set -e
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source /opt/ros/noetic/setup.bash
if [ ! -e "$ROOT/src/CMakeLists.txt" ]; then
  ln -s /opt/ros/noetic/share/catkin/cmake/toplevel.cmake "$ROOT/src/CMakeLists.txt"
fi
chmod +x "$ROOT"/host_scripts/*.sh "$ROOT"/src/*/scripts/*.py 2>/dev/null || true
cd "$ROOT"
catkin_make "$@"
