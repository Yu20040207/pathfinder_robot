"""看门狗兜底启动的 remaps 解包（2026-11-20 崩溃回归）。

历史 bug：`SPECS` 里 rear 的 remaps 写成扁平 `('/scan', '/scan_rear')`，
`for src, dst in state.remaps` 把字符串当序列解包 →
`ValueError: too many values to unpack (expected 2)`，看门狗进程崩、
systemd 反复重启（当天计数 67），期间两个雷达都没人管。

这里用轻量 rclpy / sensor_msgs 桩件导入工具脚本，只测纯函数，不启动 ROS。
"""
from __future__ import annotations

import importlib.util
import pathlib
import sys
import types

ROOT = pathlib.Path(__file__).resolve().parents[1]
TOOL = ROOT / 'tools' / 'lidar_watchdog.py'


def _install_stubs() -> None:
    if 'rclpy' in sys.modules:
        return

    class _Node:                                  # noqa: D401 - 仅作基类
        def __init__(self, *args, **kwargs) -> None:
            pass

    rclpy = types.ModuleType('rclpy')
    rclpy.init = lambda *a, **k: None
    rclpy.shutdown = lambda *a, **k: None
    rclpy.spin = lambda *a, **k: None
    executors = types.ModuleType('rclpy.executors')
    executors.MultiThreadedExecutor = type('MultiThreadedExecutor', (), {})
    node = types.ModuleType('rclpy.node')
    node.Node = _Node
    qos = types.ModuleType('rclpy.qos')
    qos.qos_profile_sensor_data = object()
    rclpy.executors = executors
    rclpy.node = node
    rclpy.qos = qos

    sensor_msgs = types.ModuleType('sensor_msgs')
    msg = types.ModuleType('sensor_msgs.msg')
    msg.LaserScan = type('LaserScan', (), {})
    sensor_msgs.msg = msg

    if 'rcl_interfaces' not in sys.modules:
        rcl = types.ModuleType('rcl_interfaces')
        srv = types.ModuleType('rcl_interfaces.srv')
        rcl.srv = srv
        sys.modules['rcl_interfaces'] = rcl
        sys.modules['rcl_interfaces.srv'] = srv

    sys.modules.update({
        'rclpy': rclpy,
        'rclpy.executors': executors,
        'rclpy.node': node,
        'rclpy.qos': qos,
        'sensor_msgs': sensor_msgs,
        'sensor_msgs.msg': msg,
    })


def _load():
    _install_stubs()
    spec = importlib.util.spec_from_file_location('lidar_watchdog_under_test', TOOL)
    module = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = module
    spec.loader.exec_module(module)
    return module


def test_specs_remaps_expand_to_pairs():
    module = _load()
    for spec in module.SPECS:
        args = module._remap_args(spec[5])
        for src, dst in args:                     # 不能抛 ValueError
            assert src.startswith('/') and dst.startswith('/')


def test_rear_remap_is_one_pair():
    module = _load()
    assert module._remap_args((('/scan', '/scan_rear'),)) == [('/scan', '/scan_rear')]


def test_flat_tuple_still_accepted():
    module = _load()
    assert module._remap_args(('/scan', '/scan_rear')) == [('/scan', '/scan_rear')]


def test_none_and_garbage_are_safe():
    module = _load()
    assert module._remap_args(None) == []
    assert module._remap_args(()) == []
    assert module._remap_args(('single',)) == []


# ------------------------------------------------- 2026-11-29 图里发布者消失
def test_publisher_missing_due_waits_for_grace_then_fires():
    """前雷达“进程活着、老订阅者照旧收帧、新进程看不见发布者”的卡死。

    现场（2026-11-29 16:19）：`/scan` 对老订阅者仍是 10.7 Hz，
    但 `ros2 topic info /scan` → `Publisher count: 0`、`ros2 node list` 无该节点 →
    重启后的 `frontier_explorer` 收不到扫描 → 手机点导航被拒 `preflight failed: scan`。
    静默判据完全失效（看门狗一直在收帧），只能用图里的发布者数量兜住。
    """
    due = _load().publisher_missing_due
    assert not due(100.0, 103.0, -60.0, 5.0, 15.0)      # 5 s 宽限内不动手
    assert due(100.0, 105.5, -60.0, 5.0, 15.0)          # 宽限过了 → 重启
    assert not due(100.0, 130.0, 120.0, 5.0, 15.0)      # 冷却期内不与 respawn 打架
    assert not due(0.0, 130.0, -60.0, 5.0, 15.0)        # 没记录过消失 → 不判
