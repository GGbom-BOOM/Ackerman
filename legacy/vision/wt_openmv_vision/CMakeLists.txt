cmake_minimum_required(VERSION 3.0.2)
project(wt_openmv_vision)

find_package(catkin REQUIRED COMPONENTS
  geometry_msgs
  rospy
  std_msgs
  sensor_msgs
  message_generation
)

catkin_python_setup()

add_message_files(
  FILES
  Person.msg
  PersonArray.msg
  VisionStatus.msg
)

generate_messages(
  DEPENDENCIES
  std_msgs
)

catkin_package(
  CATKIN_DEPENDS geometry_msgs rospy std_msgs sensor_msgs message_runtime
)

catkin_install_python(PROGRAMS
  scripts/vision_node.py
  scripts/safety_interlock.py
  scripts/calibrate_person_box.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY launch config models camera_firmware docs
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)

if(CATKIN_ENABLE_TESTING)
  catkin_add_nosetests(test/test_person_gate.py)
endif()
