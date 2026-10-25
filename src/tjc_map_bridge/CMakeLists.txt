cmake_minimum_required(VERSION 3.0.2)
project(tjc_map_bridge)

find_package(catkin REQUIRED COMPONENTS
  geometry_msgs
  rospy
  tf2_ros
)

catkin_python_setup()
catkin_package(
  CATKIN_DEPENDS geometry_msgs rospy tf2_ros
)

catkin_install_python(
  PROGRAMS scripts/tjc_map_bridge_node.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(
  DIRECTORY config launch
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)


