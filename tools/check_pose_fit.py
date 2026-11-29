#!/usr/bin/env python3
"""量化“实时扫描”和“静态地图”对不对得上（只读，不发任何控制指令）。

用途：手机上说“雷达跟房间不重合 / 车像比雷达快”时，先跑这个，用数字判断是
**位姿漂了**还是**地图里根本没有那面墙**。

做法：把 `/scan_merged` 的每个点按当前 `map→base_footprint` 投到地图上，
算“每个点离最近的墙多远”的平均值，再在位置上搜一个最优刚体偏移。
  * 平均值 < 10 cm、最优偏移 < 5 cm/2°  → 位姿是准的，问题在地图/新障碍
  * 平均值 20~40 cm、最优偏移 ~1 m/10°  → **AMCL 位姿漂了**，先重新定位

现场记录（2026-11-29 窄房间事故）：漂移时 35.5 cm，重新定位后 5.8 cm。

用法（车上，需 ROS 环境）：
    source /opt/ros/humble/setup.bash && source ros2_ws/install/setup.bash
    /usr/bin/python3 tools/check_pose_fit.py [--wide]
`--wide` 把搜索放到 ±2 m / ±20°（约 1~2 分钟），默认 ±0.6 m / ±12°。
"""
from __future__ import annotations

import argparse
import math
import time

import numpy as np
import rclpy
import tf2_ros
from nav_msgs.msg import OccupancyGrid
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import (DurabilityPolicy, HistoryPolicy, QoSProfile,
                       ReliabilityPolicy, qos_profile_sensor_data)
from rclpy.time import Time
from scipy.ndimage import distance_transform_edt
from sensor_msgs.msg import LaserScan


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument('--wide', action='store_true', help='±2 m / ±20° 大范围搜索')
    parser.add_argument('--map', default='/map', help='静态地图话题（默认 /map）')
    parser.add_argument('--scan', default='/scan_merged', help='扫描话题')
    args = parser.parse_args()

    rclpy.init()
    node = Node('check_pose_fit')
    box: dict = {}
    qmap = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                      reliability=ReliabilityPolicy.RELIABLE,
                      history=HistoryPolicy.KEEP_LAST)
    node.create_subscription(OccupancyGrid, args.map,
                             lambda m: box.setdefault('map', m), qmap)
    node.create_subscription(LaserScan, args.scan,
                             lambda m: box.__setitem__('scan', m),
                             qos_profile_sensor_data)
    buffer = tf2_ros.Buffer()
    tf2_ros.TransformListener(buffer, node)

    t0 = time.time()
    while time.time() - t0 < 25 and not {'map', 'scan'} <= set(box):
        rclpy.spin_once(node, timeout_sec=0.3)
    if not {'map', 'scan'} <= set(box):
        print('缺数据：', [k for k in ('map', 'scan') if k not in box])
        return 1

    occupancy, scan = box['map'], box['scan']
    info = occupancy.info
    grid = np.array(occupancy.data, dtype=np.int16).reshape(info.height, info.width)
    walls = grid >= 65
    dist = distance_transform_edt(~walls) * info.resolution

    transform = None
    for _ in range(20):
        rclpy.spin_once(node, timeout_sec=0.3)
        try:
            transform = buffer.lookup_transform('map', 'base_footprint', Time(),
                                                Duration(seconds=0.5))
            break
        except Exception:                                   # noqa: BLE001
            continue
    if transform is None:
        print('拿不到 map→base_footprint（AMCL 还没发 TF？先重新定位）')
        return 1

    tx = transform.transform.translation.x
    ty = transform.transform.translation.y
    yaw0 = 2 * math.atan2(transform.transform.rotation.z,
                          transform.transform.rotation.w)
    points = []
    angle = scan.angle_min
    for r in scan.ranges:
        if math.isfinite(r) and scan.range_min < r < min(scan.range_max, 8.0):
            points.append((r * math.cos(angle), r * math.sin(angle)))
        angle += scan.angle_increment
    pts = np.array(points)
    print(f'位姿 ({tx:.2f}, {ty:.2f}, {math.degrees(yaw0):.1f}°)  扫描点 {len(pts)}')

    res, ox, oy = info.resolution, info.origin.position.x, info.origin.position.y

    def mean_dist(dx: float, dy: float, dyaw: float) -> float:
        c, s = math.cos(yaw0 + dyaw), math.sin(yaw0 + dyaw)
        xs = tx + dx + c * pts[:, 0] - s * pts[:, 1]
        ys = ty + dy + s * pts[:, 0] + c * pts[:, 1]
        col = ((xs - ox) / res).astype(int)
        row = ((ys - oy) / res).astype(int)
        ok = (col >= 0) & (col < info.width) & (row >= 0) & (row < info.height)
        if ok.sum() < 100:
            return 9.9
        return float(dist[row[ok], col[ok]].mean())

    base = mean_dist(0.0, 0.0, 0.0)
    print(f'当前位姿：扫描点平均离最近墙 {base * 100:.1f} cm'
          f'（<10 cm 算准；20 cm 以上基本就是漂了）')
    span, step, yaw_step = (2.0, 0.1, 2.0) if args.wide else (0.6, 0.1, 2.0)
    best = (9.9, 0.0, 0.0, 0.0)
    for dyaw in np.deg2rad(np.arange(-span * 10, span * 10 + .1, yaw_step)):
        for dx in np.arange(-span, span + 1e-9, step):
            for dy in np.arange(-span, span + 1e-9, step):
                value = mean_dist(float(dx), float(dy), float(dyaw))
                if value < best[0]:
                    best = (value, float(dx), float(dy), float(dyaw))
    print(f'最优偏移：dx={best[1]:+.2f} m dy={best[2]:+.2f} m '
          f'dyaw={math.degrees(best[3]):+.0f}° → 平均 {best[0] * 100:.1f} cm')
    if base > 0.20 and best[0] < 0.05:
        print('结论：**位姿漂了** → 先在手机点「重新定位 📍」，别急着再跑导航')
    elif base > 0.20:
        print('结论：位姿和地图都不太对 → 检查是不是换了地图 / 房间是新建的')
    else:
        print('结论：位姿与地图一致，扫描对不上的地方应该是地图里没有的新物体')
    rclpy.shutdown()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
