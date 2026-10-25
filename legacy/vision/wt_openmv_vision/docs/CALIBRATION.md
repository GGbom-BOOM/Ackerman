# 安全距离参考框标定与运行

当前视觉只做 YOLO 行人检测和“安全距离提前框”判断，不再识别红绿灯。
安全联锁不再使用雷达 40 cm 条件、1.5 秒人物保持或 15 秒 TEB 自动绕行。

## 1. 生成参考框

1. 将相机固定在实车最终安装位置。
2. 把行人或人偶放到你希望提前停车的位置，例如车前 0.8 m。
3. 从电脑抓取一张完整相机画面，例如 `live_safe.jpg`。
4. 在树莓派运行：

```bash
source /opt/ros/noetic/setup.bash
source ~/tarkbot_ws/devel/setup.bash
rosrun wt_openmv_vision calibrate_person_box.py \
  --image /tmp/live_safe.jpg \
  --output-image /tmp/live_safe_box.jpg
```

脚本会选出画面中最大的行人框并输出：

```yaml
person_gate_configured: true
person_safe_box: [x, y, width, height]
```

同时生成带黄色参考框的预览图。

## 2. 写入配置

把脚本输出写进 `config/vision.yaml`：

```yaml
person_gate_configured: true
person_safe_box: [0.31, 0.18, 0.38, 0.57]
person_safe_height_scale: 1.00
person_safe_bottom_tolerance: 0.04
person_gate_center_band: 0.35
```

运行判定：

- 行人框高度达到参考框高度的 `1.00` 倍；
- 行人框底边达到参考框底边的允许误差范围内；
- 行人框中心位于参考框中心左右 `0.35` 的画面宽度内。

三个条件同时满足时，`in_safe_zone=true`，安全节点立即发布零 `/cmd_vel`。
行人在框外或画面中消失后，立即恢复转发导航速度。

## 3. 安全行为

```text
/vision/persons -> safety_interlock.py -> /cmd_vel
move_base       -> /nav_cmd_vel --------^
```

- `/cmd_vel` 仍然只由 `safety_interlock.py` 发布。
- 视觉超时、导航命令超时或参考框未配置时停车。
- 不再订阅 `/scan_filtered`，不再判断雷达 40 cm。
- 不设置人物离开保持时间。
- 不设置持续挡路后的自动绕行计时器。
- 不订阅、不发布任何红绿灯话题。

## 4. 调试

```bash
~/start_navigation_safe.sh \
  ~/tarkbot_ws/src/tarkbot_navigation/maps/tarkbot_map.yaml \
  publish_vision_debug:=true start_vision_view:=true
```

调试画面中：

- 黄色矩形：标定的安全距离提前框；
- 绿色检测框：行人尚未进入提前框；
- 红色检测框：行人已进入提前框，车辆停车。
