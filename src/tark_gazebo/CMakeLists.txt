cmake_minimum_required(VERSION 3.0.2)
project(tark_gazebo)

## Compile as C++11, supported in ROS Kinetic and newer
# add_compile_options(-std=c++11)

## Find catkin macros and libraries
## if COMPONENTS list like find_package(catkin REQUIRED COMPONENTS xyz)
## is used, also find other catkin packages
## 注意：gazebo_ros_pkgs 是 metapackage，只提供 package.xml、不带 gazebo_ros_pkgsConfig.cmake，
## 写进 find_package 会让整个包配置失败（以前就是这么挂的）。依赖具体的包即可。
##
## 这里不再需要 gazebo_ros_control / controller_manager：仿真下位机是自研插件，
## 直接驱动关节，走的是 Gazebo 自己的物理接口，中间没有 ros_control 这一层。
## gazebo_dev 提供 Gazebo 头文件与库(内部会 find_package(gazebo))，
## gazebo_plugins / gazebo_ros 是运行期依赖：前者提供 libgazebo_ros_joint_state_publisher.so，
## 后者提供 spawn_model 等 launch 里用的节点。
find_package(catkin REQUIRED COMPONENTS
  gazebo_dev
  gazebo_plugins
  gazebo_ros
  geometry_msgs
  nav_msgs
  roscpp
  tf2
  tf2_ros
  urdf
)

## System dependencies are found with CMake's conventions
# find_package(Boost REQUIRED COMPONENTS system)


## Uncomment this if the package has a setup.py. This macro ensures
## modules and global scripts declared therein get installed
## See http://ros.org/doc/api/catkin/html/user_guide/setup_dot_py.html
# catkin_python_setup()

################################################
## Declare ROS messages, services and actions ##
################################################

## To declare and build messages, services or actions from within this
## package, follow these steps:
## * Let MSG_DEP_SET be the set of packages whose message types you use in
##   your messages/services/actions (e.g. std_msgs, actionlib_msgs, ...).
## * In the file package.xml:
##   * add a build_depend tag for "message_generation"
##   * add a build_depend and a exec_depend tag for each package in MSG_DEP_SET
##   * If MSG_DEP_SET isn't empty the following dependency has been pulled in
##     but can be declared for certainty nonetheless:
##     * add a exec_depend tag for "message_runtime"
## * In this file (CMakeLists.txt):
##   * add "message_generation" and every package in MSG_DEP_SET to
##     find_package(catkin REQUIRED COMPONENTS ...)
##   * add "message_runtime" and every package in MSG_DEP_SET to
##     catkin_package(CATKIN_DEPENDS ...)
##   * uncomment the add_*_files sections below as needed
##     and list every .msg/.srv/.action file to be processed
##   * uncomment the generate_messages entry below
##   * add every package in MSG_DEP_SET to generate_messages(DEPENDENCIES ...)

## Generate messages in the 'msg' folder
# add_message_files(
#   FILES
#   Message1.msg
#   Message2.msg
# )

## Generate services in the 'srv' folder
# add_service_files(
#   FILES
#   Service1.srv
#   Service2.srv
# )

## Generate actions in the 'action' folder
# add_action_files(
#   FILES
#   Action1.action
#   Action2.action
# )

## Generate added messages and services with any dependencies listed here
# generate_messages(
#   DEPENDENCIES
#   std_msgs  # Or other packages containing msgs
# )

################################################
## Declare ROS dynamic reconfigure parameters ##
################################################

## To declare and build dynamic reconfigure parameters within this
## package, follow these steps:
## * In the file package.xml:
##   * add a build_depend and a exec_depend tag for "dynamic_reconfigure"
## * In this file (CMakeLists.txt):
##   * add "dynamic_reconfigure" to
##     find_package(catkin REQUIRED COMPONENTS ...)
##   * uncomment the "generate_dynamic_reconfigure_options" section below
##     and list every .cfg file to be processed

## Generate dynamic reconfigure parameters in the 'cfg' folder
# generate_dynamic_reconfigure_options(
#   cfg/DynReconf1.cfg
#   cfg/DynReconf2.cfg
# )

###################################
## catkin specific configuration ##
###################################
## The catkin_package macro generates cmake config files for your package
## Declare things to be passed to dependent projects
## INCLUDE_DIRS: uncomment this if your package contains header files
## LIBRARIES: libraries you create in this project that dependent projects also need
## CATKIN_DEPENDS: catkin_packages dependent projects also need
## DEPENDS: system dependencies of this project that dependent projects also need
## 本包不对外导出库与头文件（插件由 Gazebo 在运行期按 .so 名字加载，
## 驱动节点是独立可执行文件），所以这里只列字符串消息包。
## gazebo_ros 是运行期依赖(launch 里的 spawn_model)，不导出给别的包，
## 也就不写进 CATKIN_DEPENDS —— 写了会被 catkin 要求同时有 build_depend。
catkin_package(
  CATKIN_DEPENDS geometry_msgs nav_msgs roscpp tf2 tf2_ros
)

###########
## Build ##
###########

## Specify additional locations of header files
## Your package locations should be listed before other locations
include_directories(
  include
  ${catkin_INCLUDE_DIRS}
)

## 仿真下位机：Gazebo 模型插件，在仿真里扮演真机的下位机(收 (v, ω) 做阿克曼逆解算，
## 驱动前桥舵机与两个后轮，并用后轮编码器反算 odom)。
## 输出为 libtarkbot_sim_mcu.so，URDF 里用 filename="libtarkbot_sim_mcu.so" 引用，
## 所以必须落在 Gazebo 能搜到的路径上：devel/lib 与 install/lib 都在默认搜索路径里
## (GAZEBO_PLUGIN_PATH 由 ROS 的 setup.bash 设成 <工作空间>/lib)。
add_library(tarkbot_sim_mcu
  src/tarkbot_sim_mcu.cpp
)
add_dependencies(tarkbot_sim_mcu ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})
target_link_libraries(tarkbot_sim_mcu
  ${catkin_LIBRARIES}
  ${GAZEBO_LIBRARIES}
)

## 场景动画：Gazebo 世界插件，负责红绿灯时序和行人沿斑马线往返。
## 在 world 的 <plugin> 块里用 filename="libtarkbot_scene_anim.so" 引用，
## 所以和 tarkbot_sim_mcu 一样必须落在 Gazebo 的默认插件搜索路径 (devel/lib / lib)。
## 实现与参数说明见 src/tarkbot_scene_anim.cpp 和 worlds/tarkbot.world 末尾。
add_library(tarkbot_scene_anim
  src/tarkbot_scene_anim.cpp
)
add_dependencies(tarkbot_scene_anim ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})
target_link_libraries(tarkbot_scene_anim
  ${catkin_LIBRARIES}
  ${GAZEBO_LIBRARIES}
)

## Add cmake target dependencies of the library
## as an example, code may need to be generated before libraries
## either from message generation or dynamic reconfigure
# add_dependencies(${PROJECT_NAME} ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})

## ROS 侧驱动节点：订阅 cmd_vel -> 阿克曼限幅 -> 下发 (v, ω) 给仿真下位机。
## 取代原来的 Python 脚本 scripts/tarkbot_sim_drive.py，名字保持不变，
## roslaunch/rosrun tark_gazebo tarkbot_sim_drive 的用法不用改。
add_executable(tarkbot_sim_drive
  src/tarkbot_sim_drive.cpp
)
add_dependencies(tarkbot_sim_drive ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})
target_link_libraries(tarkbot_sim_drive
  ${catkin_LIBRARIES}
)

#############
## Install ##
#############

# all install targets should use catkin DESTINATION variables
# See http://ros.org/doc/api/catkin/html/adv_user_guide/variables.html

## Mark executable scripts (Python etc.) for installation
## in contrast to setup.py, you can choose the destination
# catkin_install_python(PROGRAMS
#   scripts/my_python_script
#   DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
# )

## 驱动节点：可执行文件装到 lib/<包名>/
install(TARGETS tarkbot_sim_drive
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

## 插件动态库：必须装到 lib/，和 devel 空间一样是 Gazebo 的默认插件搜索路径
install(TARGETS tarkbot_sim_mcu tarkbot_scene_anim
  LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
)

## Mark other files for installation (e.g. launch and bag files, etc.)
## 本包只管仿真这一侧：launch、worlds 装在包根。
## 模型（urdf / meshes / gazebo 描述 / rviz 配置）在 tarkbot_gazebo 包里，
## 由那个包自己安装；这里通过 $(find tarkbot_gazebo) 跨包引用。
install(DIRECTORY launch
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)
install(DIRECTORY worlds
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)
## 场地底板贴图与材质脚本：world 里用 file://media/... 引用，
## GAZEBO_RESOURCE_PATH 会在 launch 里指向包根目录。
install(DIRECTORY media
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)

#############
## Testing ##
#############

## Add gtest based cpp test target and link libraries
# catkin_add_gtest(${PROJECT_NAME}-test test/test_tark_gazebo.cpp)
# if(TARGET ${PROJECT_NAME}-test)
#   target_link_libraries(${PROJECT_NAME}-test ${PROJECT_NAME})
# endif()

## Add folders to be run by python nosetests
# catkin_add_nosetests(test)
