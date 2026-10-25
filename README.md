# Tarkbot ROS 1 Noetic Workspace

基于树莓派 4B、Ubuntu 20.04 和 ROS Noetic 的 TarkBot R5 阿克曼机器人工程。
仓库包含真机底盘、激光定位、move_base/TEB 导航、Gazebo 仿真和 TJC 串口屏地图显示。

> [!WARNING]
> 当前视觉包不可用。旧实现位于 `legacy/vision/wt_openmv_vision`，**不在 `src/` 中，不会参与编译**。
> 视觉需要重新编写、标定和实车调试。视觉完成前，请使用不含视觉的自主导航流程。

## 硬件型号

| 项目 | 型号 / 规格 |
| --- | --- |
| 主控 | Raspberry Pi 4B，Ubuntu 20.04 arm64，ROS 1 Noetic |
| 底盘 | TarkBot R5 阿克曼底盘 |
| 底盘串口 | CH340 USB 串口，230400 8N1 |
| 激光雷达 | RPLIDAR C1，460800 8N1，10 Hz，Standard 模式 |
| 显示屏 | 淘晶驰 TJC3224T128_011N，320×240，串口 9600 8N1 |
| 屏幕接口 | 树莓派 GPIO UART：`/dev/ttyS0`，别名 `/dev/tjc_screen` |

底盘为阿克曼转向结构，不能原地旋转；最小转弯半径约 `0.55 m`。

## 目录结构

```text
src/
  tarkbot_robot/          底盘驱动、URDF TF、雷达启动
  tarkbot_navigation/     地图、激光定位、move_base、TEB、航点导航
  tarkbot_gazebo/         机器人模型和仿真插件
  tark_gazebo/            Gazebo 世界、场地、仿真底盘驱动
  jie_ware/               激光定位、LaserScan 滤波等
  rplidar_ros/            RPLIDAR 驱动
  tjc_map_bridge/         TJC 串口屏地图和车辆箭头

screen_project/            TJC HMI、TFT 和地图资源
host_scripts/              真机导航和屏幕启动脚本
scripts/udev/              串口设备 udev 规则
docs/                      硬件、视觉状态说明
legacy/                    旧视觉和旧视觉安全启动文件，仅作参考
```

## 环境依赖

真机目标环境：

- Ubuntu 20.04 arm64
- ROS 1 Noetic
- Raspberry Pi 4B

建议安装：

```bash
sudo apt update
sudo apt install \
  ros-noetic-navigation \
  ros-noetic-teb-local-planner \
  ros-noetic-laser-filters \
  ros-noetic-gmapping \
  ros-noetic-map-server \
  ros-noetic-joint-state-publisher \
  ros-noetic-teleop-twist-keyboard \
  python3-serial python3-opencv python3-numpy
```

虚拟机运行 Gazebo 仿真还需要：

```bash
sudo apt install \
  ros-noetic-desktop-full \
  ros-noetic-gazebo-ros-pkgs
```

## 编译

不要复制其他机器的 `build/`、`devel/`、`install/`。

```bash
git clone https://github.com/GGbom-BOOM/-.git ~/tarkbot_ws
cd ~/tarkbot_ws
chmod +x setup_ros_workspace.sh host_scripts/*.sh
./setup_ros_workspace.sh
source devel/setup.bash
```

`setup_ros_workspace.sh` 会创建 catkin 顶层 `src/CMakeLists.txt`、设置脚本执行权限并执行 `catkin_make`。

## 串口设备

设备别名：

```text
/dev/tarkbot_base  底盘 CH340 串口，230400
/dev/rplidar       RPLIDAR C1，460800
/dev/tjc_screen    GPIO UART ttyS0，9600
```

安装 udev 规则：

```bash
sudo cp scripts/udev/*.rules /etc/udev/rules.d/
sudo udevadm control --reload-rules
sudo udevadm trigger
sudo usermod -aG dialout "$(id -un)"
```

重新登录后生效。`99-tarkbot.rules` 中的雷达序列号是当前硬件，换雷达后需要修改。

## 真机自主导航

### 1. 上电前检查

- 车轮架空或确保周围无人；
- 底盘串口和雷达串口都已连接；
- 电源稳定，建议使用足够的 5V 电源；
- 地图文件存在，且地图 YAML 内的 `image:` 路径可用。

检查设备：

```bash
ls -l /dev/tarkbot_base /dev/rplidar
```

### 2. 一键启动真机导航

真机建议使用现场建好的地图，例如 `site1.yaml`：

```bash
cd ~/tarkbot_ws
source /opt/ros/noetic/setup.bash
source devel/setup.bash

./host_scripts/start_navigation.sh \
  "$PWD/src/tarkbot_navigation/maps/site1.yaml"
```

该命令会启动：

```text
tarkbot_robot real_bringup
tarkbot_navigation real_localization
tarkbot_navigation real_nav
```

如果只是使用仓库内默认的校园地图：

```bash
./host_scripts/start_navigation.sh
```

自定义串口：

```bash
./host_scripts/start_navigation.sh \
  "$PWD/src/tarkbot_navigation/maps/site1.yaml" \
  robot_port:=/dev/ttyUSB0 lidar_port:=/dev/ttyUSB1
```

### 3. 手动分终端启动

终端 1：底盘、URDF TF、雷达：

```bash
source ~/tarkbot_ws/devel/setup.bash
roslaunch tarkbot_robot real_bringup.launch
```

终端 2：地图、雷达滤波、激光定位：

```bash
source ~/tarkbot_ws/devel/setup.bash
roslaunch tarkbot_navigation real_localization.launch \
  map:=$HOME/tarkbot_ws/src/tarkbot_navigation/maps/site1.yaml
```

终端 3：move_base + TEB：

```bash
source ~/tarkbot_ws/devel/setup.bash
roslaunch tarkbot_navigation real_nav.launch
```

启动后检查：

```bash
rostopic hz /scan
rostopic hz /odom
rostopic echo -n1 /scan | grep frame_id
rosrun tf tf_echo map base_footprint
```

必须看到：

```text
/scan 约 10 Hz
/scan frame_id: lidar_link
map -> base_footprint 持续存在
```

### 4. 远程 RViz 发送自主导航目标

在笔记本 Ubuntu 上运行：

```bash
source /opt/ros/noetic/setup.bash
export ROS_MASTER_URI=http://<树莓派IP>:11311
export ROS_IP=<笔记本IP>
rviz
```

如果笔记本有本仓库，推荐直接加载配置：

```bash
rviz -d ~/tarkbot_ws/src/tarkbot_navigation/config/nav.rviz
```

RViz 中：

1. Fixed Frame 选择 `map`；
2. 如果定位位姿明显错误，使用 `2D Pose Estimate` 给粗略初始位姿；
3. 确认激光点与地图重合、`map -> base_footprint` 稳定；
4. 使用 `2D Nav Goal` 在地图上点击并拖出目标朝向；
5. move_base/TEB 会自主规划并行驶到目标点。

注意：RViz 只负责显示和发送目标，实际导航运行在树莓派上。不要在电脑上再启动一套 `move_base`。

### 5. 多航点自主导航

航点表在：

```text
src/tarkbot_navigation/config/waypoints.yaml
```

先启动导航栈，再另开终端：

```bash
source ~/tarkbot_ws/devel/setup.bash
roslaunch tarkbot_navigation waypoint_nav.launch
```

运行顺序由 YAML 中的 `waypoints` 列表决定，`dwell` 表示到达后停留秒数。换一航点文件：

```bash
roslaunch tarkbot_navigation waypoint_nav.launch \
  waypoints_file:=/绝对路径/another_waypoints.yaml
```

航点坐标使用 `map` 坐标系，不是 Gazebo `world` 坐标系。未知区域目标会导致规划失败。

### 6. 建图与保存地图

真机建图：

```bash
roslaunch tarkbot_navigation real_mapping.launch
roslaunch tarkbot_navigation slam.launch rviz:=true
roslaunch tarkbot_navigation save_map.launch \
  map_name:=$HOME/tarkbot_ws/src/tarkbot_navigation/maps/site1
```

建图和定位导航不要同时运行，`gmapping` 和 `lidar_loc` 不能同时发布 `map -> odom`。

## TJC 串口屏

屏幕工程：

```text
screen_project/tjc_map_screen.HMI
screen_project/tjc_map_screen.tft
screen_project/assets/map_screen_320x240.png
```

使用 `tjc_map_screen.tft` 通过 FAT32 TF 卡烧录，或在 USART HMI 中打开 HMI 工程后下载。
通信参数：

```text
9600 8N1
```

导航启动后，另开终端运行：

```bash
./host_scripts/start_screen.sh
```

屏幕节点优先读取 `map -> base_footprint` TF，TF 暂时不可用时回退 `/amcl_pose`，
不会直接使用 `/odom`。屏幕上显示地图和车辆箭头；屏幕不是安全联锁的一部分。

## Ubuntu 虚拟机 Gazebo 仿真

仿真建议使用 Ubuntu 20.04 + ROS Noetic + Gazebo Classic，虚拟机至少 8 GB 内存、4 核 CPU，
并开启 3D 加速。不要把 catkin 工作区放在共享文件夹或 `/mnt/hgfs` 中。

### 1. 编译

```bash
git clone https://github.com/GGbom-BOOM/-.git ~/tarkbot_ws
cd ~/tarkbot_ws
chmod +x setup_ros_workspace.sh host_scripts/*.sh
./setup_ros_workspace.sh
source devel/setup.bash
```

### 2. 一键仿真导航

```bash
roslaunch tarkbot_navigation sim_nav.launch
```

它会启动 Gazebo、机器人模型、静态地图、`lidar_loc`、move_base/TEB 和 RViz。

在 RViz 中点击 `2D Nav Goal`，即可让仿真车自主导航到目标点。

无图形界面或机器较慢时：

```bash
roslaunch tarkbot_navigation sim_nav.launch gui:=false rviz:=false
```

### 3. 仿真键盘控制

```bash
rosrun teleop_twist_keyboard teleop_twist_keyboard.py \
  _speed:=0.25 _turn:=0.5
```

阿克曼底盘不能原地转向，优先使用直行和弧线控制。

### 4. 仿真建图

```bash
roslaunch tarkbot_navigation sim_slam.launch
roslaunch tarkbot_navigation save_map.launch \
  map_name:=$HOME/tarkbot_ws/src/tarkbot_navigation/maps/my_map
```

如果 Gazebo 黑屏或 OpenGL 报错，可临时使用软件渲染：

```bash
export LIBGL_ALWAYS_SOFTWARE=1
```

## 常见问题

### `/cmd_vel` 没有输出

真机导航由 `real_navigation.launch` 中的 `move_base` 直接发布 `/cmd_vel`。
旧的安全联锁 launch 已移到 `legacy/`，未启用视觉前不要使用它。

### RViz 没有地图

确认 `map_server` 正常运行，并检查地图 YAML：

```bash
roslaunch tarkbot_navigation real_localization.launch \
  map:=$HOME/tarkbot_ws/src/tarkbot_navigation/maps/site1.yaml
```

### 地图打开失败

地图 YAML 中的 `image` 应使用相对文件名或正确绝对路径。仓库内地图已改为相对路径。

### 雷达或底盘串口不存在

```bash
ls -l /dev/tarkbot_base /dev/rplidar
```

检查 udev 规则、USB 线、供电和 `dialout` 组。

### `map -> base_footprint` 不存在

检查：

```bash
rosrun tf tf_echo odom base_footprint
rosrun tf tf_echo map odom
```

必须先有 `odom -> base_footprint`，再由 `lidar_loc` 或 gmapping 提供 `map -> odom`。

### 定位后车在地图中位置不对

确认地图和现场一致，并使用 RViz 的 `2D Pose Estimate` 重新给初始位姿。
不要在定位尚未收敛时发送导航目标。

## 安全说明

- 第一次上车必须架空车轮确认转向和前进方向。
- 自主导航前确认急停可用。
- 当前视觉不可用，不能把视觉当作防撞或停车保证。
- 阿克曼底盘有最小转弯半径，窄路和死路不要强行原地掉头。

## 推送到 GitHub

本地已初始化 Git 仓库：

```bash
git status
git add .
git commit -m "Update documentation"
git push origin main
```

不要提交密码、私钥、WiFi 配置、`build/`、`devel/`、`install/`、bag 文件或日志。
