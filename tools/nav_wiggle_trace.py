#!/usr/bin/env python3
"""只读诊断：走廊里「走直线却左右摆」到底是控制环还是定位在抖。

记录一列 CSV（默认 20 Hz，文件 /tmp/nav_wiggle_<时间戳>.csv）：
  t                wall clock
  v_cmd, w_cmd     控制器原始输出 /cmd_vel_nav（RPP + 旋转 shim）
  v_out, w_out     平滑器+方向安全选择器之后 /cmd_vel_auto_forward_filtered
  v_odo, w_odo     底盘实际 /wheel/odom
  L, R             /base/motor_debug 的【实测】轮速 mm/s（看有没有打滑/拒帧）
  pose_x/y/yaw     /amcl_pose（map 系）
  mo_x/y/yaw       map->odom 变换（看 AMCL 是不是自己在跳）
  path_h05/h10     路径上「前方 0.5 m / 1.0 m 处」相对车头的方向角（rad）
                   —— 正值=路径向右拐；抖说明**规划出来的路**在摆
  path_turn        最近路径点处的转角（rad/m 曲率的近似）

判读方法：
  * path_h05/h10 稳、w_cmd 抖  → 控制器/定位问题
  * path_h05/h10 自己就抖      → 全局代价地图/规划在摆（幽灵障碍）
  * yaw 抖但 mo_yaw 稳         → 里程计/IMU 侧的航向
  * mo_yaw 抖                  → AMCL 修正（长走廊自相似时会这样）

用法（车上）：
  source /opt/ros/humble/setup.bash; source ~/Company_Project/Four-wheel-robot/ros2_ws/install/setup.bash
  python3 tools/nav_wiggle_trace.py            # Ctrl-C 结束，结束时打印汇总
只订阅，不发任何指令。
"""
import math
import sys
import time
from datetime import datetime

import rclpy
from rclpy.node import Node
from rclpy.duration import Duration
from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
from nav_msgs.msg import Odometry, Path
from std_msgs.msg import Float64MultiArray
from tf2_ros import Buffer, TransformListener

RATE_HZ = 20.0
PATH_AHEAD = (0.5, 1.0)


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


class Tracer(Node):
    def __init__(self, out):
        super().__init__('nav_wiggle_trace')
        self.out = out
        self.v_cmd = self.w_cmd = None
        self.v_out = self.w_out = None
        self.v_odo = self.w_odo = None
        self.motor = (None, None)
        self.pose = None
        self.path = None
        self.buf = Buffer()
        self.listener = TransformListener(self.buf, self)
        self.create_subscription(Twist, '/cmd_vel_nav', self._cmd, 50)
        self.create_subscription(Twist, '/cmd_vel_auto_forward_filtered', self._filt, 50)
        self.create_subscription(Odometry, '/wheel/odom', self._odo, 50)
        self.create_subscription(Float64MultiArray, '/base/motor_debug', self._motor, 50)
        self.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', self._pose, 20)
        self.create_subscription(Path, '/plan', self._plan, 5)
        self.rows = 0
        self.t0 = time.monotonic()
        self.create_timer(1.0 / RATE_HZ, self._tick)
        self.get_logger().info(
            f'记录中 → {out}\n请在长走廊里跑一段（10~20 秒即可），Ctrl-C 结束。')

    def _cmd(self, m):
        self.v_cmd, self.w_cmd = m.linear.x, m.angular.z

    def _filt(self, m):
        self.v_out, self.w_out = m.linear.x, m.angular.z

    def _odo(self, m):
        self.v_odo, self.w_odo = m.twist.twist.linear.x, m.twist.twist.angular.z

    def _motor(self, m):
        if len(m.data) >= 5:
            self.motor = (m.data[3], m.data[4])

    def _pose(self, m):
        p = m.pose.pose
        self.pose = (p.position.x, p.position.y, yaw_of(p.orientation))

    def _plan(self, m):
        self.path = m.poses

    def _map_odom(self):
        try:
            tr = self.buf.lookup_transform('map', 'odom', rclpy.time.Time(),
                                           Duration(seconds=0.3))
        except Exception:
            return None
        t = tr.transform
        return (t.translation.x, t.translation.y, yaw_of(t.rotation))

    def _path_angles(self):
        """返回 (h05, h10, turn)，单位 rad；没有路径时返回 (None, None, None)。"""
        if not self.path or self.pose is None or len(self.path) < 3:
            return None, None, None
        x, y, yaw = self.pose
        best, bd = 0, 1e9
        for i, ps in enumerate(self.path):
            d = (ps.pose.position.x - x) ** 2 + (ps.pose.position.y - y) ** 2
            if d < bd:
                bd, best = d, i
        out = []
        for target in PATH_AHEAD:
            acc, idx, prev = 0.0, best, None
            while idx < len(self.path) - 1 and acc < target:
                px, py = self.path[idx].pose.position.x, self.path[idx].pose.position.y
                qx, qy = self.path[idx + 1].pose.position.x, self.path[idx + 1].pose.position.y
                if prev is None:
                    ax, ay = x, y
                else:
                    ax, ay = prev
                acc += math.hypot(qx - px, qy - py)
                prev = (qx, qy)
                idx += 1
            px, py = self.path[idx].pose.position.x, self.path[idx].pose.position.y
            out.append(wrap(math.atan2(py - y, px - x) - yaw))
        turn = None
        if 0 < best < len(self.path) - 1:
            a, b, c = (self.path[best - 1].pose, self.path[best].pose,
                       self.path[best + 1].pose)
            d1 = math.atan2(b.position.y - a.position.y, b.position.x - a.position.x)
            d2 = math.atan2(c.position.y - b.position.y, c.position.x - b.position.x)
            turn = wrap(d2 - d1)
        return out[0], out[1], turn

    def _tick(self):
        h05, h10, turn = self._path_angles()
        mo = self._map_odom()
        p = self.pose or (None, None, None)
        l, r = self.motor
        vals = [time.time(),
                self.v_cmd, self.w_cmd, self.v_out, self.w_out,
                self.v_odo, self.w_odo, l, r,
                p[0], p[1], p[2],
                mo[0] if mo else None, mo[1] if mo else None, mo[2] if mo else None,
                h05, h10, turn]
        self.out.write(','.join('' if v is None else f'{v:.6f}' for v in vals) + '\n')
        self.rows += 1
        if self.rows % (int(RATE_HZ) * 5) == 0:
            self.out.flush()
            self.get_logger().info(f'已记录 {self.rows} 行 '
                                   f'({time.monotonic() - self.t0:.0f} s)')


def main():
    rclpy.init()
    stamp = datetime.now().strftime('%Y%m%d_%H%M%S')
    path = f'/tmp/nav_wiggle_{stamp}.csv'
    with open(path, 'w', encoding='utf-8') as out:
        out.write('t,v_cmd,w_cmd,v_out,w_out,v_odo,w_odo,L_meas,R_meas,'
                  'pose_x,pose_y,pose_yaw,mo_x,mo_y,mo_yaw,path_h05,path_h10,path_turn\n')
        node = Tracer(out)
        try:
            rclpy.spin(node)
        except KeyboardInterrupt:
            pass
        finally:
            out.flush()
            node.get_logger().info(f'结束：{node.rows} 行 → {path}')
            node.destroy_node()
            rclpy.try_shutdown()


if __name__ == '__main__':
    sys.exit(main())
