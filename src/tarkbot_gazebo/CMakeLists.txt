cmake_minimum_required(VERSION 3.0.2)
project(tarkbot_gazebo)

find_package(catkin REQUIRED)

catkin_package()

## 本包只装模型相关的文件，没有编译产物。
## tools/ 和 cad_export/ 是生成 robot.urdf 用的工作目录，不是运行时内容，不装。
install(DIRECTORY tarkbot_model/launch
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/tarkbot_model
)
install(DIRECTORY tarkbot_model/meshes
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/tarkbot_model
)
## gazebo/ 里是给 Gazebo 用的那份描述：碰撞体是基本体，并带仿真驱动插件
## (libtarkbot_sim_mcu.so 等，见 tark_gazebo 包)。它由 robot.urdf 手工同步而来。
install(DIRECTORY tarkbot_model/gazebo
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/tarkbot_model
)
install(DIRECTORY tarkbot_model/rviz
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/tarkbot_model
)
install(FILES tarkbot_model/robot.urdf
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/tarkbot_model
)
