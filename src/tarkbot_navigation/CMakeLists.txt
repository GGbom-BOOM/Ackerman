cmake_minimum_required(VERSION 3.0.2)
project(tarkbot_navigation)

find_package(catkin REQUIRED)

catkin_package()

catkin_install_python(PROGRAMS scripts/waypoint_nav.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY config launch maps
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)
