# Tarkbot 校园静态地图说明

本文对应以下交付物：

| 文件 | 作用 |
| --- | --- |
| `maps/tarkbot_map.pgm` | 192×192、0.05 m 的静态占据栅格 |
| `maps/tarkbot_map.yaml` | map_server 地图描述（resolution / origin / 阈值） |
| `config/costmap_common_params.yaml` | move_base 公共代价地图参数（footprint / 膨胀） |
| `config/local_costmap_params.yaml` | 局部代价地图，已加 static_layer |
| `scripts/generate_static_map.py` | 从 Gazebo 地板贴图重新生成上述 PGM/YAML |
| `maps/tarkbot_map_slam.pgm` / `.yaml` | 旧的 sim_slam 地图备份（只有墙，273 个障碍格；原 274 格中有一格是红绿灯，取消其碰撞体后已抹除） |

## 1. 地图来源

Gazebo 里的场地底板是 `tark_gazebo/worlds/tarkbot.world` 中的
`road_base`：

- 尺寸 `3.000 × 3.000 × 0.050 m`，pose `(0, 0, -0.025)`，顶面正好 `z = 0`；
- 顶面贴图 `tark_gazebo/media/materials/textures/field_floor.png`
  （2048×2048），整张图铺满 3×3 m，不平铺、不旋转材质；
- 这张贴图是用户原图 `/home/hh/地板.png`
  **逆时针旋转 90° 后缩放到 2048×2048** 的版本。

因此静态地图不能直接拿原图缩放，必须按 Gazebo 实际的 box 顶面 UV
采样，否则方向和尺寸都会错。

## 2. 坐标变换

### 2.1 贴图 → world

Gazebo Classic 11 的 `MeshManager::CreateBox` 里，顶面
`faces[2] = {2,6,5,1}` 配的 UV 是
`(X,0), (0,0), (0,Y), (X,Y)`，代入四个顶点
`(+1,-1), (+1,+1), (-1,+1), (-1,-1)` 后得到：

```text
u = (1.5 - world_y) / 3        # u 沿 world -y 增加
v = (1.5 - world_x) / 3        # v 沿 world -x 增加
```

Ogre 在 OpenGL 下把 PNG 的第 0 行（图像上边）原样上传到 `v = 0`，
所以 `px = u*2048`、`py = v*2048`。反解：

```text
world_x = 1.5 - (py + 0.5) * 3 / 2048
world_y = 1.5 - (px + 0.5) * 3 / 2048
```

注意这里的 90° 旋转：**不是** `u=x, v=y`。上一版地图方向不对，
就是因为按 `u=x, v=y` 采样了。

### 2.2 world → map

`gazebo.launch` 的 spawn 位姿是：

```text
-x -0.54  -y 0.34  -z 0  -Y -1.5708
```

`TarkbotSimMcu` 把 odom 初始化为 `(0,0,0)`，之后按底盘相对运动积分，
所以 map/odom 原点就是出生点：

- map 的 +x 轴 = 车的初始车头方向 = world **-y**；
- map 的 +y 轴 = world **+x**。

```text
map_x = 0.34 - world_y
map_y = world_x + 0.54
```

### 2.3 每个栅格格心的采样公式

栅格参数沿用原 `tarkbot_map.yaml`：

```text
192 × 192, resolution 0.05 m, origin (-5, -5, 0), frame_id = map
cell (i,j) 中心：map_x = -5 + (i+0.5)*0.05
                 map_y = -5 + (j+0.5)*0.05
```

合并上面的变换，脚本对每个格心采样贴图：

```text
px = (1.16 + map_x) / 3 * 2048 - 0.5
py = (2.04 - map_y) / 3 * 2048 - 0.5
```

`-0.5` 是为了取最近像素中心。场地在 map 系里覆盖
`x ∈ [-1.16, 1.84]`、`y ∈ [-0.96, 2.04]`，正好 60×60 个格心。

## 3. 栅格语义

| PGM 值 | map_server 输出 | 含义 |
| --- | --- | --- |
| `254` | `0`（free） | 白色可通行道路 |
| `0` | `100`（occupied） | 黄色道路边线、建筑、场地外沿 |
| `205` | `-1`（unknown） | 3×3 m 场地以外的区域 |

YAML 用 `occupied_thresh: 0.65`、`free_thresh: 0.196`：
205 落在两者之间，按未知处理，不会在 RViz 里显示成可通行。

黑色障碍物的来源：

1. **绿色建筑**：绿色掩膜闭运算补白线、填内部文字孔洞，再膨胀 30 px
   （≈4.4 cm），把建筑外圈的灰色带和黄色边线一起盖住；
2. **黄色道路边线**：黄色掩膜先做半径 4 px 的开运算，去掉细黄色箭头
   标注，再做闭运算，取外接框最大的连通域，得到外圈与场内相连的边线
   网络；建筑外圈那些独立的黄线由建筑膨胀区覆盖。
   开运算是必要的：教学楼西北角那根细黄箭头末端搭在外圈黄线上，会被
   并进最大连通域，在 0.05 m 栅格上留下 3 个斜向障碍格
   （i=85/86/87, j=89/90/91），正好卡在弯道上；
3. **外圈以外**：从图像四边泛洪，遇到外圈黄线停止，得到切角三角形
   和场地外区域。

以下图案是**标线**，不是障碍，保持白色可通行：斑马线、车道虚线、
红点、路面箭头、停车场内标线。停车场本身是道路的一部分。

### 3.1 当前地图统计

```text
free(254)   = 2228 格 ≈ 5.57 m²
occupied(0) = 1372 格 ≈ 3.43 m²
unknown(205)= 33264 格
自由空间连通域：1 个（2228 格），没有孤岛
自由空间 bbox：i = 79..134, j = 83..139
出生点 (0,0) 栅格 (i=100,j=100)：free，离最近障碍 0.25 m
```

道路净宽（黄线内沿之间）约 0.403 m，在 0.05 m 栅格上正好保住
8 个格心（0.40 m）。生成脚本只按格心采样、不做“碰到黄线就算障碍”
的面积占比判断，否则两侧各吃掉 1~2 格，0.4 m 的路会只剩
0.20~0.30 m。

## 4. 与 Gazebo 地板的实测对应

为确认方向，使用一个俯视相机在 Gazebo 里渲染地板：

- 相机 pose `(0, 0, 2.4, 0, 1.5708, 0)`，水平 FOV 1.5 rad，1024×1024；
- 从截图中分割出四栋绿色建筑，把渲染像素质心按
  `world_x=(512.5-v)*2.4/f, world_y=(512.5-u)*2.4/f`
  （`f=549.594`）变换到 world，再变换到 map；
- 与生成的 PGM 中四个黑色连通域的质心比较：

| 建筑 | 俯视截图 → map (m) | 地图黑色连通域 (m) | 偏差 |
| --- | --- | --- | --- |
| 左上宿舍楼 | (-0.158, 1.271) | (-0.173, 1.271) | 0.015 m |
| 右上宿舍楼 | (1.019, 1.054) | (1.025, 1.060) | 0.009 m |
| 左下教学楼 | (-0.264, 0.048) | (-0.259, 0.048) | 0.005 m |
| 右下图书馆 | (1.021, -0.145) | (1.025, -0.154) | 0.010 m |

四栋楼全部对上，偏差 ≤2 cm（主要是 U 形教学楼质心受停车场开口影响
和 0.05 m 栅格量化造成的）。这说明地图内容与 Gazebo 地板在 world
坐标里是同一位姿、同一尺度。

RViz 的 Fixed Frame 是 `map`。由于 map 系相对 world 转了 90°，而
贴图在 box 顶面上也转了 90°，两者刚好抵消：**RViz 里地图的显示方向
与 `field_floor.png` 的正常显示方向一致**。不要拿 RViz 截图直接和
Gazebo GUI 的世界视角逐像素比较，先按上面的 map↔world 公式变换。

## 5. 代价地图参数

`config/costmap_common_params.yaml` 的关键值：

```yaml
footprint: [[-0.115, -0.094], [-0.115, 0.094], [0.115, 0.094], [0.115, -0.094]]
footprint_padding: 0.0
inflation_radius: 0.05
cost_scaling_factor: 9.0
```

- footprint 来自 `robot.urdf` 网格实测：车长 0.23 m（x ±0.115），
  车宽 0.187 m（y ±0.094，已把车轮外沿包进去）；
- `cellDistance(0.05) = ceil(0.05/0.05) = 1` 格，膨胀缓存只覆盖到 0.05 m；
  - 第 1 圈（0.05 m）≤ `inscribed_radius`（0.094 m）⇒ 253；
  - 第 2 圈（0.10 m）不在缓存 ⇒ 0；
- 8 格宽道路（障碍在第 0/7 格）的代价截面：

```text
253 | 0 | 0 | 0 | 0 | 0 | 0 | 253
```

中间 6 格（0.30 m）可通行，车宽 0.187 m 左右各剩约 5.6 cm。

0.05 m 是 0.05 m 栅格下最小的一圈有效膨胀；再调到 0.04 或更小，
`cellDistance` 仍是 1，代价图完全一样。这一圈只覆盖 4 邻域，斜对角的
障碍角没有 253；GlobalPlanner 可能在路口贴角，TEB 的 footprint 约束
会兜底。只有设成 0 才会让 253 圈消失，不推荐：GlobalPlanner 会贴墙
规划，TEB 可能因 footprint 约束拒绝跟踪。
当前 `cost_scaling_factor: 9.0` 只影响第 2 圈及以外；1 圈半径下
它实际不参与计算，保留是为了以后调大半径时有合适的衰减。

其他相关设置：

- `static_layer` 同时加在 global 和 local costmap：教学楼、宿舍楼、
  图书馆是画在地板上的，不是实体墙，`/scan` 打不到；只用
  `obstacle_layer` 时 TEB 在路口切弯可能切进建筑；
- `track_unknown_space: true`：保持场地外 205 为未知，不当作可通行；
- GlobalPlanner `allow_unknown: false`：只在白色道路自由区规划；
- `obstacle_layer` 用 `/scan_filtered`，动态的行人等仍由激光实时标记，
  静态地图不包含它们；红绿灯已取消碰撞体，不再出现在激光里。

## 6. 重新生成

```bash
cd /home/hh/tarkbot_ws
python3 src/tarkbot_navigation/scripts/generate_static_map.py \
        --preview /tmp/tarkbot_map_preview.png
```

依赖 `python3-numpy`、`python3-scipy`、`python3-pil`。本机 scipy 装在
用户 site-packages，必须用普通的 `python3`，不要加 `-I` / `-S`。

脚本里与场地强相关的常量：

```python
VENUE_HALF = 1.5      # road_base 3 m × 3 m
SPAWN_X = -0.54       # gazebo.launch 的 spawn
SPAWN_Y = 0.34
BUILDING_DILATE_PX = 30
YELLOW_OPEN_PX = 4    # 去掉与外圈黄线相连的细箭头（宽 1~3 px）
```

以下情况必须改常量后重跑，不能只改 YAML：

- 换了 `field_floor.png`（例如用户重新画了图）；
- 改了 `road_base` 的尺寸或贴图方式；
- 改了 `gazebo.launch` 的 spawn 位姿；
- 改了场地中心在 world 里的位置。

## 7. 使用

```bash
roslaunch tarkbot_navigation sim_nav.launch
```

`sim_nav.launch` 默认就加载 `maps/tarkbot_map.yaml`。RViz 的 Fixed
Frame 已设为 `map`，用工具栏 “2D Nav Goal” 发送目标即可。

需要旧 SLAM 地图时：

```bash
roslaunch tarkbot_navigation sim_nav.launch \
  map:=$(find tarkbot_navigation)/maps/tarkbot_map_slam.yaml
```

## 8. 限制

- 地图只对当前贴图、当前 3×3 m 场地、当前 spawn 位姿有效；
- 建筑和黄线是“画”在地板上的，不是物理碰撞体，导航必须靠
  static_layer 约束；人在 Gazebo 里撞不进建筑，但代价地图会把它当障碍；
- 车道净宽 0.40 m，车宽 0.187 m，两侧余量合计约 0.10 m；TEB 的
  `min_obstacle_dist` 是 0.04 m，靠这个余量通过；
- 阿克曼底盘最小转弯半径 0.55 m，在 0.40 m 宽的道路内不能原地掉头，
  掉头要利用路口或停车场；
- 场地外是 unknown，GlobalPlanner 不会往场地外规划；
- 行人等会动的物体不写进静态地图，由 laser obstacle layer 实时处理；
  红绿灯没有碰撞体，既不进静态地图也不进激光，只剩视觉模型。
