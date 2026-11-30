#!/usr/bin/env python3
"""只读审计：每次新 `/plan` 都判一次「这条弯是必要的吗」。

判据：把路径首尾连成弦，沿弦逐 1 cm 采样静态地图
  * 弦**穿墙**（有占用格）→ 弯是必要的（绕墙/过门），不是规划器的事；
  * 弦**全在空闲区**、但路径横向偏差 > 阈值 → **规划器自己在绕代价**，
    这类才是「两点之间明明直线能过」的真问题，记下来并立刻打印。

输出：
  /tmp/plan_audit_<时间戳>.csv   每次规划一行（含诊断字段）
  终端（journal/log 里）只打印「可疑」的那些，避免刷屏。

用法（车上，只读，不发任何指令）：
  source /opt/ros/humble/setup.bash; source <repo>/ros2_ws/install/setup.bash
  python3 tools/plan_audit.py [--threshold 0.35]
"""
import argparse
import math
import sys
import time
from datetime import datetime

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from nav_msgs.msg import OccupancyGrid, Path

LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                     durability=DurabilityPolicy.TRANSIENT_LOCAL)


class PlanAudit(Node):
    def __init__(self, out, threshold, chord_step=0.01):
        super().__init__('plan_audit')
        self.out = out
        self.threshold = threshold
        self.step = chord_step
        self.map = None
        self.last_t = 0.0
        self.n = 0
        self.suspects = 0
        self.create_subscription(Path, '/plan', self._plan, 5)
        self.create_subscription(OccupancyGrid, '/map', self._map, LATCHED)
        self.get_logger().info(
            f'审计中：弦空闲但偏差 > {threshold:.2f} m 才算可疑 → {out}')

    def _map(self, msg):
        self.map = msg

    # ---- 地图采样：-1 未知 / 0 空闲 / 1 占用 ----
    def _cls(self, x, y):
        if self.map is None:
            return -1
        info = self.map.info
        cx = int((x - info.origin.position.x) / info.resolution)
        cy = int((y - info.origin.position.y) / info.resolution)
        if not (0 <= cx < info.width and 0 <= cy < info.height):
            return -1
        v = self.map.data[cy * info.width + cx]
        if v < 0:
            return -1
        return 1 if v >= 65 else 0

    def _plan(self, msg):
        now = time.monotonic()
        if now - self.last_t < 1.0 or len(msg.poses) < 4:
            return
        self.last_t = now
        pts = [(p.pose.position.x, p.pose.position.y) for p in msg.poses]
        ax, ay = pts[0]
        bx, by = pts[-1]
        L = math.hypot(bx - ax, by - ay)
        if L < 1.0:
            return
        ux, uy = (bx - ax) / L, (by - ay) / L
        dev = [(-(x - ax) * uy + (y - ay) * ux) for x, y in pts]
        span = max(dev) - min(dev)
        plen = sum(math.hypot(pts[i + 1][0] - pts[i][0], pts[i + 1][1] - pts[i][1])
                   for i in range(len(pts) - 1))
        # 弦上占用格统计
        occ = unk = 0
        n = int(L / self.step)
        first_hit = None
        for i in range(n + 1):
            x = ax + ux * i * self.step
            y = ay + uy * i * self.step
            c = self._cls(x, y)
            if c == 1:
                occ += 1
                if first_hit is None:
                    first_hit = (round(x, 2), round(y, 2))
            elif c == -1:
                unk += 1
        # 路径自身是否穿墙
        path_occ = sum(1 for x, y in pts if self._cls(x, y) == 1)
        # 摆的"瓣"数：偏差序列穿过中位线的次数（直线应=0~1，绕代价会来回穿）
        if len(dev) >= 8:
            mu = sum(dev) / len(dev)
            lobes = sum(1 for a, b in zip(dev, dev[1:]) if (a - mu) * (b - mu) < 0)
        else:
            lobes = 0
        self.n += 1
        suspect = occ == 0 and unk < max(3, 0.15 * self.n) and span > self.threshold
        self.out.write(
            f'{datetime.now():%H:%M:%S},{len(pts)},{L:.2f},{plen:.2f},{plen / L:.3f},'
            f'{span:.2f},{occ},{unk},{path_occ},{lobes},{int(suspect)}\n')
        self.out.flush()
        if suspect:
            self.suspects += 1
            self.get_logger().warn(
                f'可疑第 {self.suspects} 次：弦长 {L:.2f} m **弦上无墙**（占用 0 / 未知 {unk}），'
                f'但规划偏差 {span:.2f} m、绕行 {plen / L:.2f}×，'
                f'路径自身穿墙 {path_occ} 点 → 规划器在绕代价，不是必要的弯')
        elif occ and self.n % 20 == 0:
            self.get_logger().info(
                f'（第 {self.n} 次规划：弦上占用 {occ} 点 @ {first_hit} → 这条弯是必要的）')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--threshold', type=float, default=0.35)
    ap.add_argument('--out', default=None)
    a, _ = ap.parse_known_args()
    rclpy.init()
    out_path = a.out or f'/tmp/plan_audit_{datetime.now():%Y%m%d_%H%M%S}.csv'
    with open(out_path, 'w', encoding='utf-8') as f:
        f.write('time,n_pts,chord_m,path_m,detour_ratio,dev_span_m,'
                'chord_occ,chord_unk,path_occ,lobes,suspect\n')
        node = PlanAudit(f, a.threshold)
        try:
            rclpy.spin(node)
        except KeyboardInterrupt:
            pass
        finally:
            node.get_logger().info(
                f'结束：共审 {node.n} 条路径，可疑 {node.suspects} 条 → {out_path}')
            node.destroy_node()
            rclpy.try_shutdown()


if __name__ == '__main__':
    sys.exit(main())
