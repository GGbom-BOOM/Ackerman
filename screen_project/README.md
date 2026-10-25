# ROS 1 Noetic 地图屏

这是给 `TJC3224T128_011N`（320×240、无触摸）准备的 3 m × 3 m
地图显示方案。屏幕显示图片资源 `0`，ROS 1 节点优先读取 `map -> base_footprint` TF（可用 `target_frame` 改帧），将定位后的地图位置和
航向换算成屏幕坐标，并用黄色三角形箭头叠加在地图上。

![320×240 屏幕预览](assets/preview_with_car.png)

已生成并验证的文件：

- [tjc_map_screen.HMI](tjc_map_screen.HMI)：可继续编辑的陶晶驰工程。
- [tjc_map_screen.TFT](tjc_map_screen.tft)：SD 卡烧录使用的生产文件。
- [assets/map_screen_320x240.png](assets/map_screen_320x240.png)：地图图片资源
  `0`，页面已设置为此图片作为背景。

工程已经通过 COM5 写入当前屏幕。下载完成后由 `connect` 和 `sendme` 验证，
屏幕仍在 `9600 / 8N1`，当前页面为 `page0`。

## 坐标约定

- 地图区域：屏幕左上角 `(0, 0)` 到 `(239, 239)`，保持正方形比例。
- 物理范围：默认屏幕停车场的 `/odom=(0,0)` 对应地图像素 `(80,80)`；地图原点默认 `(-1.0, -2.0)`，覆盖 3 m × 3 m。
- ROS 坐标：X 向右、Y 向上、yaw 逆时针为正。
- 屏幕坐标：X 向右、Y 向下，节点会自动翻转 Y。
- 图标形状：三角形尖端表示车头，尾部两点表示车尾。

如果你们的地图原点不是中心点，只需修改
`map_origin_x`、`map_origin_y` 和 `map_size_m`，不需要改代码。

## 陶晶驰工程

当前工程使用图片资源 ID `0`。如需从空工程重新制作：

1. 使用 USART HMI 新建工程，设备型号选择 `TJC3224T128_011N`，方向为
   横屏，分辨率 `320×240`，通讯参数 `9600 / 8N1`。
2. 切换到“图片”，导入 `assets/map_screen_320x240.png`。不要再次缩放，
   保证它在工程中的资源 ID 是 `0`。
3. 在 `program.s` 中确认 `bauds=9600`，编译并下载工程。
4. 屏幕刷新完全部资源后再启动 ROS 节点。节点会先发送 `pic 0,0,0`
   恢复地图，再发送三条 `line` 指令绘制小车三角形。

不要使用图片控件作为页面背景。当前实现依赖图片资源可以直接被
`pic 0,0,0` 刷到屏幕上；如果工程中没有资源 0，屏幕会变黑或保留旧画面。

也可以把 [tjc_map_screen.TFT](tjc_map_screen.tft) 放到 FAT32 格式的 TF 卡
根目录。根目录只能有一个 `.tft` 文件；断电插卡、重新上电等待烧录，
烧完后断电取卡并再次上电。

## 在 Ubuntu 20.04 / ROS Noetic 中运行

```bash
sudo apt install python3-serial
sudo usermod -aG dialout "$USER"
# 注销并重新登录，使 dialout 权限生效
```

把 `ros1_ws/src/tjc_map_bridge` 放进现有的 catkin 工作空间，然后执行：

```bash
chmod +x ros1_ws/src/tjc_map_bridge/scripts/tjc_map_bridge.py
cd ~/catkin_ws
catkin_make
source devel/setup.bash
roslaunch tjc_map_bridge tjc_map_bridge.launch port:=/dev/ttyUSB0
```

如果机器人导航参考帧不是 `base_footprint`：

```bash
roslaunch tjc_map_bridge tjc_map_bridge.launch \
  port:=/dev/ttyUSB0 odom_topic:=/your_odom_topic
```

常用参数都在
[config/tjc_map_bridge.yaml](ros1_ws/src/tjc_map_bridge/config/tjc_map_bridge.yaml)
中。`port` 应使用 Ubuntu 里实际枚举的 TTL 设备，常见为 `/dev/ttyUSB0`；
当前的 Windows COM5 不能直接传给原生 Ubuntu 中运行的 Noetic 节点。

## 验证

不连接 ROS 环境也可以验证纯坐标换算：

```bash
PYTHONPATH=ros1_ws/src/tjc_map_bridge/src \
  python3 -m unittest discover -s ros1_ws/src/tjc_map_bridge/test -v
```

节点运行时会以 8 Hz 重画地图和三角形。若串口意外拔出，它会自动重连；
屏幕通讯波特率必须与 `baudrate` 参数一致。

当前屏幕标记微调：

```yaml
heading_offset_rad: -1.57079632679   # 车辆箭头顺时针旋转 90°
marker_offset_x: 0.0
marker_offset_y: 8.0                 # 箭头下移 8 像素
```
