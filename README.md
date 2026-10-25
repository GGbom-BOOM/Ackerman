# Tarkbot ROS 1 Noetic Workspace

树莓派 4B / Ubuntu 20.04 / ROS Noetic 的机器人工程源码。

## 硬件型号

| 项目 | 型号 / 规格 |
| --- | --- |
| 主控 | Raspberry Pi 4B，Ubuntu 20.04 arm64，ROS 1 Noetic |
| 底盘 | TarkBot R5 阿克曼底盘 |
| 底盘串口 | CH340 USB 串口，230400 8N1 |
| 激光雷达 | RPLIDAR C1，460800 8N1，10 Hz，Standard 模式 |
| 显示屏 | 淘晶驰 TJC3224T128_011N，320×240，串口 9600 8N1 |
| 屏幕接口 | 树莓派 GPIO UART：`/dev/ttyS0`，设备别名 `/dev/tjc_screen` |

## 重要：视觉包当前不可用

当前视觉实现已移到：

```text
legacy/vision/wt_openmv_vision
```

它**不在** `src/` 中，因此不会被 `catkin_make` 编译，也不应直接运行。该视觉包
需要重新设计、标定和实车调试。详细状态见 [docs/VISION_STATUS.md](docs/VISION_STATUS.md)。

旧的视觉安全启动脚本和 launch 也已移到 `legacy/navigation/`，在视觉重写完成前
不要使用。

## 目录结构

```text
src/
  tarkbot_robot/          底盘驱动、TF、雷达
  tarkbot_navigation/     地图、定位、move_base/TEB
  tarkbot_gazebo/         机器人模型
  tark_gazebo/            Gazebo 场地和世界
  jie_ware/               激光定位、LaserScan 滤波等
  rplidar_ros/            RPLIDAR 驱动
  tjc_map_bridge/         TJC 串口屏地图/车辆箭头
screen_project/           陶晶驰 HMI、TFT 和地图资源
host_scripts/             启动导航和屏幕的脚本
scripts/udev/             串口设备 udev 规则
legacy/                   旧视觉和旧安全启动文件，仅作参考
```

## 环境依赖

- Ubuntu 20.04 arm64
- ROS 1 Noetic
- Gazebo Classic
- Python 3.8
- `python3-serial`
- `python3-opencv`
- `python3-numpy`
- `ros-noetic-teb-local-planner`

示例安装：

```bash
sudo apt update
sudo apt install \
  ros-noetic-teb-local-planner \
  python3-serial python3-opencv python3-numpy
```

## 编译

不要提交或复制其他机器的 `build/`、`devel/` 和 `install/`。

```bash
git clone <仓库地址> tarkbot_ws
cd tarkbot_ws
chmod +x setup_ros_workspace.sh host_scripts/*.sh
./setup_ros_workspace.sh
source devel/setup.bash
```

如果已经有 catkin 工作区，也可以把本仓库的 `src/*` 放进现有工作区后执行
`catkin_make`。

## 串口设备

本工程使用以下设备名：

```text
/dev/tarkbot_base
/dev/rplidar
/dev/tjc_screen
```

安装 udev 规则：

```bash
sudo cp scripts/udev/*.rules /etc/udev/rules.d/
sudo udevadm control --reload-rules
sudo udevadm trigger
sudo usermod -aG dialout "$(id -un)"
```

重新登录后生效。`rplidar` 规则中包含一处设备序列号；换雷达后需要重新确认。

## 启动导航

确认底盘、雷达和地图文件存在后：

```bash
./host_scripts/start_navigation.sh
```

也可以指定地图：

```bash
./host_scripts/start_navigation.sh \
  "$PWD/src/tarkbot_navigation/maps/tarkbot_map.yaml"
```

## 启动串口屏

屏幕工程文件：

```text
screen_project/tjc_map_screen.HMI
screen_project/tjc_map_screen.tft
screen_project/assets/map_screen_320x240.png
```

先将 `tjc_map_screen.tft` 烧录到 TJC3224T128_011N，或在 USART HMI 中打开
`.HMI` 后重新下载。屏幕通信参数为 `9600 8N1`。

```bash
./host_scripts/start_screen.sh
```

屏幕节点优先读取 `map -> base_footprint` TF；TF 暂时不可用时回退 `/amcl_pose`，
不会用 `/odom` 冒充地图位姿。

## 视觉重写说明

视觉包不是“改一个参数就能用”的状态。重新实现时至少需要覆盖：

1. MV-H7 相机取图和启动/重连；
2. 行人或手机屏幕目标的稳定检测；
3. 安全距离标定和目标框阈值；
4. 与导航速度控制的安全联锁；
5. 实车静态、动态和断线测试。

在重新验证前，建议只使用不含视觉的 `host_scripts/start_navigation.sh`。

## 推送到 GitHub

```bash
git init
git add .
git commit -m "Initial ROS1 Tarkbot workspace"
git branch -M main
git remote add origin <仓库地址>
git push -u origin main
```

不要提交密码、私钥、WiFi 配置、bag 文件或编译输出。
