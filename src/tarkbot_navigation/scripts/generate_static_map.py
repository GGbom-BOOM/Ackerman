#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""从 Gazebo 地板贴图生成 tarkbot 校园静态地图（PGM + YAML）。

为什么不能用 /home/hh/地板.png 直接缩放：
  Gazebo 里 3 m x 3 m 的 road_base 顶面贴的是
  tark_gazebo/media/materials/textures/field_floor.png。
  那张图是用户原图逆时针转 90 度后拉到 2048 x 2048 的版本。

  Gazebo 的 unit_box 顶面 UV 不是按 x/y 直铺，而是转了 90 度。
  gazebo11 的 MeshManager::CreateBox 里顶面 faces[2] = {2,6,5,1}
  依次配 (u,v) = (X,0), (0,0), (0,Y), (X,Y)，代入顶点坐标
  (+1,-1),(+1,+1),(-1,+1),(-1,-1) 后得到：

      u = (1.5 - world_y) / 3      # u 沿 world -y 增加
      v = (1.5 - world_x) / 3      # v 沿 world -x 增加

  Ogre 在 OpenGL 下把 PNG 的第 0 行（图像上边）原样上传到 v=0，
  所以 px = u*2048，py = v*2048。反解贴图 -> world：

      world_x = 1.5 - (py + 0.5) * 3 / 2048
      world_y = 1.5 - (px + 0.5) * 3 / 2048

  仿真车出生位姿是 (-0.54, 0.34, yaw=-90deg)，map/odom 原点就是
  出生点、x 轴朝车头，于是 world -> map 也是固定的：

      map_x = 0.34 - world_y
      map_y = world_x + 0.54

  合起来就是本脚本的栅格采样。注意：贴图相对 world 转了 90 度，
  map 系相对 world 也转了 90 度，两者刚好抵消，所以 RViz（Fixed
  Frame=map）里看到的地图方向和 field_floor.png 的显示方向一致。
  判断标准是把地图按 map->world 变换回去后与 Gazebo 地板俯视图重合；
  本仓库已用俯视相机核对过四栋楼的质心，误差 < 2 cm。

像素语义（按用户要求）：
  白 254 : 可通行道路。斑马线、车道虚线、红点、路面箭头都是标线，保持可通行。
  黑 0   : 黄色道路边线、建筑外墙/绿化带、场地外沿。
  灰 205 : 3 m x 3 m 场地之外的未知区域。

生成方法：
  1. 绿色建筑 -> 闭运算补白线 -> 填内部文字孔洞 -> 膨胀 30 px
     （30 px ≈ 4.4 cm，正好盖住建筑外圈的灰色带 + 黄色边线）。
  2. 黄色掩膜先做开运算去掉细箭头标注，再做闭运算，取外接框最大的
     连通域 = 外圈与场内相连的黄色边线网络；建筑外圈的独立黄线由建筑
     膨胀区覆盖。中心虚线、箭头等孤立标线不进来。从图像四边做泛洪，
     得到外圈边线以外的区域。
     开运算是必要的：教学楼西北角那根细黄箭头与外圈黄线相连，不处理
     会在弯道上留下 3 个斜向障碍格。
  3. 建筑膨胀区 | 黄色边线网络 | 外圈以外 = 障碍物高分辨率掩膜。
  4. 对每个 0.05 m 栅格的中心点采样该掩膜：
     中心落在障碍物 -> 0，否则 -> 254；场地外 -> 205。
     只采中心点（不做面积占比阈值）是为了保住 0.40 m 路宽：
     贴图里黄线内沿之间正好约 275 px = 0.403 m，在 0.05 m 栅格上
     正好覆盖 8 个格心；如果按“碰到黄线就算障碍”会吃掉两侧各 1~2 格，
     0.4 m 的路只剩 0.20~0.30 m。

依赖：python3-numpy、python3-scipy、python3-pil（Ubuntu 20.04 默认源）。
注意：本机 scipy 装在用户 site-packages，必须用普通 python3 运行；
不要加 -I / -S。
"""

import argparse
import math
import os
import sys
from pathlib import Path

import numpy as np
from PIL import Image
from scipy import ndimage


# ---- 与 maps/tarkbot_map.yaml 完全一致的栅格参数 -------------------------
RESOLUTION = 0.05
ORIGIN_X = -5.0
ORIGIN_Y = -5.0
GRID_W = 192
GRID_H = 192

# ---- 场地 / 出生位姿（来自 tark_gazebo/worlds/tarkbot.world 和 gazebo.launch）
VENUE_HALF = 1.5          # road_base 是 3 m x 3 m，中心在 world (0,0)
SPAWN_X = -0.54
SPAWN_Y = 0.34

# ---- 贴图处理参数（2048 x 2048 像素） ------------------------------------
GREEN_MORPH_CLOSE = 4     # 补绿区上的白线（实际绿区通常不被白线切穿）
BUILDING_DILATE_PX = 30   # 覆盖灰色带 + 黄色边线；30 px ≈ 4.4 cm
YELLOW_CLOSE_PX = 8       # 跨过白色网格线，把外圈黄线闭合成环
YELLOW_OPEN_PX = 4        # 先开运算去掉细黄线标注（箭头），保留宽黄边线

# ---- 输出值 ---------------------------------------------------------------
FREE = 254
OCCUPIED = 0
UNKNOWN = 205


def disk(radius):
    """半径为 radius 像素的圆形结构元。"""
    y, x = np.ogrid[-radius:radius + 1, -radius:radius + 1]
    return x * x + y * y <= radius * radius


def load_texture(path):
    img = Image.open(path).convert('RGB')
    a = np.asarray(img).astype(np.int16)
    if a.shape[0] != a.shape[1]:
        raise ValueError('贴图必须是正方形，实际 %s' % (a.shape,))
    return a


def build_obstacle_mask(a):
    """返回高分辨率障碍物布尔掩膜（True = 不可通行）。"""
    r, g, b = a[..., 0], a[..., 1], a[..., 2]

    # 绿色建筑（深绿 ~ (85,118,55)；外部深灰/橄榄色不满足 g-r>15）
    green = (g > 70) & (g - r > 15) & (g - b > 25) & (r < 160)
    green = ndimage.binary_closing(green, disk(GREEN_MORPH_CLOSE))
    green = ndimage.binary_fill_holes(green)
    building = ndimage.binary_dilation(green, disk(BUILDING_DILATE_PX))

    # 黄色：边线、中心虚线、停车场箭头都会进来；这里只取最大连通域，
    # 即外圈与场内相连的黄色道路边线。建筑外圈的独立黄线由建筑膨胀
    # 覆盖；中心虚线、箭头等孤立标线不算障碍。
    #
    # ⚠ 先做开运算：教学楼西北角有一根细黄色指示箭头，末端正好搭在外圈
    #   黄线上，会被并进最大连通域，在 0.05 m 栅格上留下 3 个斜向障碍格
    #   （i=85,j=89 / 86,90 / 87,91），卡住那个 0.40 m 宽弯道。箭头线宽
    #   只有 1~3 px，黄边线约 20 px，用半径 4 px 的开运算只去掉细标注。
    yellow = (r > 150) & (g > 120) & (b < 180) & (r - b > 40) & (g - b > 20)
    yellow = ndimage.binary_opening(yellow, disk(YELLOW_OPEN_PX))
    yellow_closed = ndimage.binary_closing(yellow, disk(YELLOW_CLOSE_PX))

    # 黄色道路边线网络 = 外接框面积最大的连通域
    labels, n = ndimage.label(yellow_closed)
    if n == 0:
        raise RuntimeError('贴图里没找到黄色区域，检查输入图')
    slices = ndimage.find_objects(labels)
    best, best_area = 0, -1
    for idx, sl in enumerate(slices, start=1):
        if sl is None:
            continue
        area = (sl[0].stop - sl[0].start) * (sl[1].stop - sl[1].start)
        if area > best_area:
            best, best_area = idx, area
    border = labels == best

    # 从图像四边泛洪：被外圈边线挡住的就是场地外沿（含切角三角形）
    seed = np.zeros(border.shape, dtype=bool)
    seed[0, :] = seed[-1, :] = seed[:, 0] = seed[:, -1] = True
    seed &= ~border
    outside = ndimage.binary_propagation(seed, mask=~border)

    return building | border | outside


def rasterize(obstacle, tex_size):
    """把高分辨率掩膜投到 192x192 / 0.05 m 栅格。

    返回 occ[j, i]：j 是 OccupancyGrid 的 y 下标（从 origin 向上），
    i 是 x 下标。写 PGM 时再上下翻转。
    """
    occ = np.full((GRID_H, GRID_W), UNKNOWN, dtype=np.uint8)
    tex_w = tex_h = tex_size

    for j in range(GRID_H):
        map_y = ORIGIN_Y + (j + 0.5) * RESOLUTION
        world_x = map_y + SPAWN_X
        if abs(world_x) > VENUE_HALF:
            continue
        for i in range(GRID_W):
            map_x = ORIGIN_X + (i + 0.5) * RESOLUTION
            world_y = SPAWN_Y - map_x
            if abs(world_y) > VENUE_HALF:
                continue

            # Gazebo box 顶面 UV：u 沿 world -y，v 沿 world -x；
            # 图像第 0 行在 v=0，所以 px 由 world_y 反解，py 由 world_x 反解。
            px = (VENUE_HALF - world_y) / (2.0 * VENUE_HALF) * tex_w - 0.5
            py = (VENUE_HALF - world_x) / (2.0 * VENUE_HALF) * tex_h - 0.5
            px = int(round(px))
            py = int(round(py))
            if px < 0 or px >= tex_w or py < 0 or py >= tex_h:
                continue
            occ[j, i] = OCCUPIED if obstacle[py, px] else FREE

    return occ


def write_pgm(path, occ):
    pgm = np.flipud(occ)  # PGM 第 0 行 = map 的 y 最大值
    Image.fromarray(pgm, mode='L').save(path)


def write_yaml(path, image_path, texture_path):
    header = """# tarkbot 校园静态地图（Gazebo 地板贴图投影到 map 系）
#
# 生成来源：{tex}
# 栅格与坐标沿用原 tarkbot_map.yaml：192x192, 0.05 m, origin (-5,-5,0)。
# map 原点 = 仿真出生位姿 (-0.54, 0.34, yaw=-90deg)：
#   map_x = 0.34 - world_y
#   map_y = world_x + 0.54
# 贴图 -> world（Gazebo box 顶面 UV：u 沿 world -y，v 沿 world -x；
# Ogre/OpenGL 上传时 PNG 第 0 行对应 v=0）：
#   world_x = 1.5 - (py+0.5)*3/2048
#   world_y = 1.5 - (px+0.5)*3/2048
#
# 值：254 白 = 可通行道路；0 黑 = 黄线/建筑/场地外沿；
#     205 灰 = 3x3 m 场地以外的未知区域。
# RViz（Fixed Frame=map）里地图方向与 field_floor.png 的显示方向一致；
# field_floor.png 本身是用户原图逆时针转 90 度后的版本。
""".format(tex=texture_path)
    body = """image: {img}
resolution: {res:.6f}
origin: [{ox:.6f}, {oy:.6f}, 0.000000]
negate: 0
occupied_thresh: 0.65
free_thresh: 0.196
""".format(img=os.path.abspath(image_path), res=RESOLUTION, ox=ORIGIN_X, oy=ORIGIN_Y)
    with open(path, 'w') as f:
        f.write(header + body)


def make_preview(path, occ):
    """可选：生成 4 倍放大的 PNG，灰色=未知，白=可通行，黑=障碍。"""
    vis = np.zeros((GRID_H, GRID_W, 3), dtype=np.uint8)
    vis[occ == FREE] = [255, 255, 255]
    vis[occ == UNKNOWN] = [110, 110, 110]
    vis[occ == OCCUPIED] = [0, 0, 0]
    Image.fromarray(np.flipud(vis)).resize(
        (GRID_W * 4, GRID_H * 4), Image.NEAREST).save(path)


def print_stats(occ):
    vals, counts = np.unique(occ, return_counts=True)
    stat = dict(zip(vals.tolist(), counts.tolist()))
    print('栅格统计：free(254)=%d  occupied(0)=%d  unknown(205)=%d'
          % (stat.get(FREE, 0), stat.get(OCCUPIED, 0), stat.get(UNKNOWN, 0)))

    free = occ == FREE
    dist = ndimage.distance_transform_edt(free)
    labels, n = ndimage.label(free)
    sizes = ndimage.sum(free, labels, range(1, n + 1)) if n else []
    print('自由空间连通域：%d 个，最大 %d 格' % (n, int(max(sizes)) if n else 0))

    ys, xs = np.nonzero(free)
    if len(xs):
        print('自由空间 bbox（栅格 i,j）：i %d..%d, j %d..%d'
              % (xs.min(), xs.max(), ys.min(), ys.max()))
    spawn_i = int((0.0 - ORIGIN_X) / RESOLUTION)      # map (0,0)
    spawn_j = int((0.0 - ORIGIN_Y) / RESOLUTION)
    print('出生点栅格 (i=%d, j=%d)：free=%s，离障碍 %.2f m'
          % (spawn_i, spawn_j, free[spawn_j, spawn_i],
             dist[spawn_j, spawn_i] * RESOLUTION))


def main():
    here = Path(__file__).resolve()
    pkg_dir = here.parents[1]
    default_tex = pkg_dir.parent / 'tark_gazebo/media/materials/textures/field_floor.png'
    default_out = pkg_dir / 'maps/tarkbot_map'

    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--texture', default=str(default_tex),
                    help='Gazebo 地板贴图（默认 %(default)s）')
    ap.add_argument('--out', default=str(default_out),
                    help='输出前缀，会生成 <out>.pgm / <out>.yaml（默认 %(default)s）')
    ap.add_argument('--preview', default='',
                    help='可选：再输出一张放大 PNG 预览')
    args = ap.parse_args()

    if not os.path.isfile(args.texture):
        sys.exit('找不到贴图：%s' % args.texture)

    a = load_texture(args.texture)
    obstacle = build_obstacle_mask(a)
    occ = rasterize(obstacle, a.shape[0])

    out_prefix = os.path.abspath(args.out)
    os.makedirs(os.path.dirname(out_prefix), exist_ok=True)
    pgm_path = out_prefix + '.pgm'
    yaml_path = out_prefix + '.yaml'
    write_pgm(pgm_path, occ)
    write_yaml(yaml_path, pgm_path, os.path.abspath(args.texture))
    if args.preview:
        make_preview(args.preview, occ)

    print('已生成：%s' % pgm_path)
    print('已生成：%s' % yaml_path)
    print_stats(occ)


if __name__ == '__main__':
    main()
