# tarkbot_navigation

Tarkbot 阿克曼底盘的 move_base 导航参数包。只放 YAML 和 launch，不含算法实现。

## 参数来源

参数基线选的是 **linorobot/linorobot**（GitHub 1112★，BSD-2-Clause），
它是 ROS1 社区里明确支持 Ackermann 的完整导航配置里收藏数最高的：

- `param/navigation/base_local_planner_ackermann_params.yaml`
- `param/navigation/costmap_common_params.yaml`
- `param/navigation/global_costmap_params.yaml`
- `param/navigation/local_costmap_params.yaml`
- `param/navigation/move_base_params.yaml`

局部规划器是 **teb_local_planner**（1358★）。TEB 原生支持阿克曼的
最小转弯半径约束，是 ROS1 上做阿克曼导航的标准选择。

另外参考了：

- **tianbot/tianracer**（163★）：完整的 Noetic 阿克曼导航包，
  `clearing_rotation_allowed: false` 和 GlobalPlanner 参数来自这里。
- **rst-tu-dortmund/teb_local_planner_tutorials**（197★）：
  `cfg/carlike/` 是 TEB 官方阿克曼示例。

## 针对 Tarkbot 的改动

| 参数 | 上游 linorobot | 本包 | 原因 |
|---|---|---|---|
| `cmd_angle_instead_rotvel` | `True` | **`False`** | Tarkbot 驱动约定 `angular.z` 是角速度 ω，不是前轮转角 |
| `wheelbase` | 0.27 | **0.15** | `robot.launch` / URDF 默认轴距 |
| `min_turning_radius` | 0.2 | **0.55** | `robot.launch` 默认值，与 URDF 前轮 ±15° 限位一致 |
| `footprint_model` | line | **polygon** | 用 URDF 网格实测外形 0.23 × 0.188 m |
| `max_vel_x` | 0.2 | **0.6** | 底盘上限 1.2 m/s，先留一半验证 |
| `clearing_rotation_allowed` | 未设置 | **false** | 阿克曼不能原地旋转 |

`cmd_angle_instead_rotvel` 是最容易抄错的一项：抄成 `True` 时 TEB 会把
“前轮转角”塞进 `angular.z`，而 Tarkbot 会把它当成 rad/s 的角速度，
转向会严重偏大。

## 雷达滤波

`config/laser_filters.yaml` + `launch/scan_filter.launch` 把 `/scan`
处理后发布到 `/scan_filtered`，代价地图订阅滤波后的话题。

实测（仿真，车静止，连采 30 帧）：自碰只在后向 ±160° 附近，每个扇区
约 3°，距离恒为 0.120~0.122 m（雷达 `range_min`）。车体 footprint 外接圆
半径是 `sqrt(0.115² + 0.094²) ≈ 0.1485 m`，因此用 0.15 m 的距离下限
就能清掉全部自碰，同时不会误删车体外的真实障碍；比角度遮罩更安全，
不会在后向留下永久盲区。

## 依赖与编译

```bash
sudo apt install ros-noetic-teb-local-planner
cd ~/tarkbot_ws
catkin_make
source devel/setup.bash
```

`move_base`、`global_planner`、`costmap_2d`、`map_server`、
`laser_filters`、`nodelet`、`gmapping` 在当前环境里已经安装。
定位用工作空间里的 `jie_ware`（`lidar_loc` 激光定位），
需要和本包一起 `catkin_make`。

## 运行

### 仿真：Gazebo + 导航 + RViz 一键启动

```bash
roslaunch tarkbot_navigation sim_nav.launch
```

这一条会启动 Gazebo、`map_server`（`maps/tarkbot_map.yaml`，由
Gazebo 地板贴图生成的校园静态地图，推导和验证见
`maps/README_static_map.md`）、`jie_ware/lidar_loc`（激光定位，发布
`map -> odom`）、雷达滤波、move_base 和 RViz（`config/nav.rviz`）。
只跑物理不开窗口：

```bash
roslaunch tarkbot_navigation sim_nav.launch gui:=false rviz:=false
```

### 只启动 move_base

`launch/move_base.launch` 只启动滤波节点和 move_base，需要外部提供：

1. `/odom` 和 `odom -> base_footprint` TF（`tarkbot_robot` 或 `tark_gazebo`）
2. `map -> odom` TF（`jie_ware` 的 `lidar_loc` 或其它定位源）
3. `/map`（map_server）
4. `/scan` 原始扫描

```bash
roslaunch tarkbot_navigation move_base.launch
```

如果滤波节点已经在别处启动，用 `start_scan_filter:=false` 避免重名。
move_base 启动时会先等 `map -> base_footprint`，`startup_delay` 默认 3 s；
外部定位/地图起得慢时可以加大。

## 建图（SLAM）

建图用 `gmapping`（`ros-noetic-gmapping`），参数在
`config/gmapping_params.yaml`，RViz 配置在 `config/mapping.rviz`。
建图链路只包含雷达滤波 + gmapping，**不启动** `map_server`、`move_base`
和定位节点：`map -> odom` 必须由 gmapping 唯一发布。

### 仿真建图

```bash
roslaunch tarkbot_navigation sim_slam.launch
```

另开一个终端遥控（仿真和真机同一套接口）：

```bash
rosrun teleop_twist_keyboard teleop_twist_keyboard.py _speed:=0.25 _turn:=0.5
```

阿克曼底盘不能原地转：`j/l` 会被驱动限幅成 0，用 `i` 直行、`u/o/m/.`
走弧线。出生点在车位里，先直行出来再沿环路绕场；最小转弯半径 0.55 m，
0.40 m 宽的内部道路不要尝试掉头。

RViz 里 Fixed Frame 是 `map`，Map 显示 `/map`（每秒刷新），
LaserScan 显示滤波后的 `/scan_filtered`。地图和红色激光点应该始终对齐。

### 保存地图

gmapping 还在运行时执行（`map_saver` 保存一次就退出）：

```bash
roslaunch tarkbot_navigation save_map.launch
# -> src/tarkbot_navigation/maps/tarkbot_map_slam.pgm
#    src/tarkbot_navigation/maps/tarkbot_map_slam.yaml
```

默认路径可以用 `map_name:=/path/to/name` 改（不带扩展名）。生成的 yaml
里 `image` 是绝对路径，地图文件搬家后要改这一行。

⚠ `maps/tarkbot_map.pgm/.yaml` 是脚本从 Gazebo 地板贴图生成的静态
地图，不要用 `map_saver` 覆盖它；SLAM 结果默认写到
`tarkbot_map_slam`，需要时用 `map:=.../maps/tarkbot_map_slam.yaml`
切换。

### 用静态地图导航

`sim_nav.launch` 的默认地图就是校园静态地图
`maps/tarkbot_map.yaml`，先停掉 `sim_slam`（建图和导航不能同时跑，
`map -> odom` 会打架），然后直接启动：

```bash
roslaunch tarkbot_navigation sim_nav.launch
```

换别的地图用 `map:=` 覆盖，例如仍用占位空地图：

```bash
roslaunch tarkbot_navigation sim_nav.launch \
  map:=$(rospack find tarkbot_navigation)/maps/empty_20m.yaml
```

仿真的定位链路和真机一样：`jie_ware/lidar_loc` 订阅 `/scan_filtered`，
收到地图后自动以静态地图的原点 (0,0,0)（即当前出生位姿）开始匹配。
它把地图上所有障碍物栅格转成距离渐变场，每帧雷达在上一帧位姿附近做
5 cm / 1° 的局部爬山，收敛后发布 `map -> odom`。整个过程只依赖雷达和
地图，不用轮式里程计做运动预测，所以 odom 打滑不会直接把定位带偏；
静态地图始终固定在 `map` 系里，不会跟着车转。
`maps/tarkbot_map.yaml` 的 map 原点与当前出生位姿 (-0.54, 0.34,
yaw=-90°) 一致，直接可用。

`sim_nav.launch` 里的定位参数：

| 参数 | 值 | 说明 |
|---|---|---|
| `base_frame` | `base_footprint` | 要估计位姿的底盘坐标系 |
| `odom_frame` | `odom` | 与底盘驱动发布的 `odom -> base_footprint` 对应 |
| `laser_frame` | `lidar_link` | 仿真雷达的 `frame_id`，TF 里存在 `base_footprint -> lidar_link` |
| `laser_topic` | `/scan_filtered` | 与代价地图使用同一份滤波后雷达数据 |
| `transform_tolerance` | `0.5` | `map -> odom` 时间戳提前 0.5 s，避免 TEB 按当前时刻查询时外推 |

> `transform_tolerance` 是对 `jie_ware/lidar_loc` 做的最小改动：原版按
> `ros::Time::now()` 发布 `map -> odom`，TEB 每 100 ms 按当前时刻查询，
> 总会碰到“查询时间比最新 TF 晚十几毫秒”的 `Extrapolation Error`。
> 改成 `now + transform_tolerance` 后行为与 AMCL 一致。

> 定位明显偏了时，RViz 的 **2D Pose Estimate** 仍然有效：
> `lidar_loc` 订阅 `/initialpose`，收到后会以新位姿重新开始局部搜索。

> RViz 的 **Fixed Frame 必须保持 `map`**。如果改成 `odom` 或
> `base_footprint`，地图和代价地图看起来会随车一起转——那是显示坐标系
> 的问题，不是定位在转。`config/nav.rviz` 默认就是 `map`。


### 真机建图

树莓派上的完整部署步骤（系统、拷贝、编译、udev、远程 RViz）见仓库
根目录 `REAL_ROBOT_PI.md`。本节只说明导航侧的启动方式。

`tarkbot_robot robot.launch` 只提供 `/odom`、`/imu` 和
`odom -> base_footprint`，不发布 `/scan`。真机统一用
`tarkbot_robot/launch/real_bringup.launch`，它把三件事一起起好：

1. 底盘串口驱动；
2. `robot_state_publisher` 加载 `tarkbot_gazebo/tarkbot_model/robot.urdf`，
   提供 `base_footprint -> ... -> lidar_link` 的 TF；
3. RPLidar C1 驱动发布 `/scan`，`frame_id=lidar_link`，460800 波特率。

```bash
roslaunch tarkbot_robot real_bringup.launch
roslaunch tarkbot_navigation slam.launch rviz:=true
```

`rplidar_ros` 已经随工作空间放在 `src/rplidar_ros`，和本包一起编译：

```bash
cd ~/tarkbot_ws
catkin_make -DCATKIN_BLACKLIST_PACKAGES="tark_gazebo" -j2
```

不要靠同时 source 两个独立工作空间：两个 `devel/setup.bash` 都会重写
`ROS_PACKAGE_PATH`，后 source 的那个会把前一个盖掉。设备名建议用 udev
固定，见 `tarkbot_robot/udev/README.md`。

建完图保存后，导航时用 `map_server` + `jie_ware` 的 `lidar_loc`，
并让它订阅 `/scan_filtered`，不要再启动 gmapping。

## 在 RViz 里使用 2D Nav

RViz 的 “2D Nav Goal” 并不是 RViz 自己导航，它只做两件事：

1. 把鼠标点的位置和拖出的朝向换算成 `map` 坐标系下的目标；
2. 发布到 `/move_base_simple/goal`。

真正规划、避障、发 `/cmd_vel` 的是 move_base + GlobalPlanner + TEB。
所以需要同时满足：

- RViz 的 Fixed Frame 是 `map`（`config/nav.rviz` 已经设好）；
- TF 链 `map -> odom -> base_footprint` 完整；
- `/map`、`/scan_filtered`、move_base 都在运行。

### 操作步骤

1. 启动 `roslaunch tarkbot_navigation sim_nav.launch`。
2. 等 RViz 里 Map、RobotModel、LaserScan 都出现，Global Costmap 有数据。
3. 点工具栏 **2D Nav Goal**（快捷键 `G`）。
4. 在地图上按住左键拖出箭头，松开即发送目标。
5. 绿色是 GlobalPlanner 的全局路径，红色是 TEB 的局部轨迹，车会沿路径行驶。
6. 到达目标后 `/move_base/status` 变为 `SUCCEEDED`（容差 0.15 m / 0.15 rad）。

实测（仿真空世界）：目标 `(1.0, 0.8)` 能正常规划并到达；
目标 `(1.0, 0.0)` 从 `(0.214, -0.015)` 出发，约 1.5 s 仿真时间完成，
终点误差 0.108 m，状态 `SUCCEEDED`。

### 仿真里的两个注意点

- 默认地图 `maps/tarkbot_map.yaml` 是从 Gazebo 地板贴图生成的校园静态
  地图，与场地严格对应（推导和验证见 `maps/README_static_map.md`），
  可以直接验证避障。`maps/empty_20m.yaml` 是 20 m × 20 m 的全自由
  占位图，只适合在空世界里验证“规划 + 跟踪”，需要时用 `map:=` 指定。
- 仿真也跑 `lidar_loc`，`/initialpose` 有节点接收：如果定位明显偏了，
  可以用“2D Pose Estimate”重新给初始位姿。
  但仍不建议在 Gazebo 里拖车：odom 由编码器积分，拖车不会更新 odom，
  `lidar_loc` 只能靠雷达重新收敛，短时间内代价地图可能和场地对不齐。
- 场内道路只有约 0.40 m 宽，而车的最小转弯半径是 0.55 m。目标尽量放在
  车道中心、让车沿直线或大弧走；在窄道里频繁修正方向时，前轮容易蹭到
  绿化带，后轮打滑会让里程计和真值差出几十厘米，`lidar_loc` 需要几秒
  才能靠雷达拉回来，这段时间里 move_base 可能判成无路可走。遇到这种
  情况先把目标改到车位出口或较宽的路口。

### 真机 / 已有地图

真机按“底盘 → 定位 → 导航”分三条 launch 启动，都跑在 Pi 上：

```bash
# 终端 1：底盘 + TF + 雷达，发布 /odom、/scan、odom -> base_footprint
roslaunch tarkbot_robot real_bringup.launch

# 终端 2：地图 + 滤波 + 定位，发布 /map、/scan_filtered、map -> odom
# 地图参数必填，换成自己在现场建好的 yaml；不要用仿真地图。
roslaunch tarkbot_navigation real_localization.launch \
  map:=$HOME/tarkbot_ws/src/tarkbot_navigation/maps/site1.yaml \
  rviz:=true

# 终端 3：move_base + TEB（滤波已由终端 2 启动）
roslaunch tarkbot_navigation real_nav.launch
```

如果 RViz 跑在上位笔记本上而不是 Pi 上，终端 2 用 `rviz:=false`
（或直接 `rviz:=true` 且设置好 `ROS_MASTER_URI`/`ROS_IP`）。

真机第一次必须先点 **2D Pose Estimate** 给 `lidar_loc` 初始位姿
（`lidar_loc` 收到地图时会先按 (0,0,0) 起算，真机上这个位置通常不对），
`map -> odom` 才会从正确的位置建立；确认激光和地图对齐后再点
2D Nav Goal。如果 move_base 比 `lidar_loc` 先起来，它可能先报一次 TF
超时，等 `lidar_loc` 发布 `map -> odom` 后代价地图会自动恢复；
`real_nav.launch` 的 `startup_delay` 默认 3 s，定位收敛慢时可以加大。

首次上真机建议先降速：`real_bringup.launch max_linear_speed:=0.3`，
同时把 `config/teb_local_planner_params.yaml` 的 `max_vel_x` 一起降到
0.3 左右，确认方向、刹车和急停都正常后再逐步放大。

## 多航点定点导航

`scripts/waypoint_nav.py` 按 `config/waypoints.yaml` 里的列表顺序，依次向
move_base 发送 8 个目标；每个点到达后按 `dwell` 原地停留指定秒数
（默认 P2/P4/P6/P8 各停 5 s）。坐标、朝向和停留时间都只改 YAML，
列表顺序就是行驶顺序。

```bash
# 终端 1：导航栈（Gazebo + 地图 + 定位 + move_base + RViz）
roslaunch tarkbot_navigation sim_nav.launch
# 终端 2：按航点表导航
roslaunch tarkbot_navigation waypoint_nav.launch
```

换一组航点：

```bash
roslaunch tarkbot_navigation waypoint_nav.launch \
  waypoints_file:=/path/to/your_waypoints.yaml
```

航点表字段：

| 字段 | 含义 |
|---|---|
| `x`, `y` | `map` 坐标系下的位置（米） |
| `yaw` | 到达时的朝向（弧度，0 = +x，逆时针为正） |
| `dwell` | 到点后原地停留秒数，0 = 不停留 |
| `name` | 日志里显示的名字，可省略 |

节点会在启动时等待 `/move_base` action server 就绪，所以两个 launch 的
启动顺序不敏感。单个目标默认超时 180 s、失败重试 1 次；某个点最终失败
时默认中止整个任务，在 YAML 里设置 `continue_on_failure: true` 可以
跳过失败点继续。其它可写在 YAML 顶部的参数：`frame_id`、`goal_timeout`、
`max_retries`、`retry_delay`、`cmd_vel_topic`。

停留期间节点会以 10 Hz 向 `/cmd_vel` 发零速度，避免到达后底盘还保持
最后一条速度指令。到达点后 move_base 会先停稳，再开始计停留时间。

默认航点表已在仿真里完整跑通：8 个目标全部 `SUCCEEDED`，P2/P4/P6/P8
四点的停留时间各为 5.0 s。注意航点必须落在建图得到的自由栅格上，
落在未知区域会报 `Failed to get a plan`。

## 已知注意事项

- 原始 `/scan` 保留自碰点，只用于调试；导航必须使用 `/scan_filtered`。
  `lidar_loc` 也接同一话题（`laser_topic:=/scan_filtered`）。
- 阿克曼底盘无原地旋转能力，恢复行为只保留保守重置；
  `clearing_rotation_allowed` 必须保持 `false`。
- TEB 的 `xy_goal_tolerance` / `yaw_goal_tolerance` 不要收得太紧，
  小车很难精确满足末端位姿。
