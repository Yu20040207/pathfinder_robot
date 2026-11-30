from geometry_msgs.msg import Twist
from fwr_bringup.auto_command_gate import AutoCommandGate


def test_state_transition_invalidates_command_and_timestamp_together():
    from geometry_msgs.msg import Twist
    gate = AutoCommandGate()
    cmd = Twist()
    cmd.linear.x = .06
    gate.observe_state('stopped', 0.)
    gate.observe_state('navigating', .01)
    gate.observe_nav(cmd, .02)
    gate.observe_state('selecting', .03)
    gate.observe_state('navigating', .04)
    assert gate.select(None, None, None, .05).linear.x == 0.
from fwr_bringup.base_bridge_core import RecoveryPermitCore


def cmd(v, w=0):
    msg = Twist()
    msg.linear.x, msg.angular.z = float(v), float(w)
    return msg


def test_default_zero_stale_and_exclusive_recovery():
    g = AutoCommandGate()
    assert g.select(cmd(.06), cmd(-.06), 'stopped', 0).linear.x == 0
    g.observe_state('navigating', 1.)
    g.observe_nav(cmd(.06), 1.)
    assert g.select(None, None, None, 1.05).linear.x == .06
    g.observe_state('reversing', 1.1)
    assert g.select(None, None, None, 1.11).linear.x == 0
    g.observe_recovery(cmd(-.06), 1.12)
    assert g.select(None, None, None, 1.13).linear.x == -.06
    assert g.select(None, None, None, 1.5).linear.x == 0
    g.manual_takeover()
    assert g.select(None, None, None, 1.14).linear.x == 0


def test_permit_denies_reverse_until_explicit_episode_and_budget():
    p = RecoveryPermitCore()
    assert not p.accept_reverse(-.06, 0.)
    assert not p.request(True, 1, 0., healthy=False, nav_inactive=True, manual_off=True)[0]
    assert p.request(True, 1, 0., healthy=True, nav_inactive=True, manual_off=True)[0]
    assert p.accept_reverse(-.06, .1)
    p.observe_distance(.11)
    assert not p.accept_reverse(-.06, .2)
    assert p.request(True, 1, .3, healthy=True, nav_inactive=True, manual_off=True)[0]
    p.observe_distance(.2)
    p.observe_distance(.1)
    assert not p.accept_reverse(-.06, .4)
    p.reset()
    assert not p.accept_reverse(-.06, .5)
    assert not p.request(True, 1, .6, healthy=True, nav_inactive=True, manual_off=True)[0]


def test_fault_or_reconnect_retires_current_episode():
    p = RecoveryPermitCore()
    assert p.request(True, 4, 0., True, True, True)[0]
    p.abort()
    assert not p.request(True, 4, .1, True, True, True)[0]
    assert p.request(True, 5, .2, True, True, True)[0]


def test_manual_takeover_latches_until_new_explicit_session():
    g = AutoCommandGate()
    g.observe_state('navigating', 1.)
    g.observe_nav(cmd(.06), 1.)
    assert g.select(None, None, None, 1.01).linear.x > 0
    g.observe_manual(True, 1.02)
    assert g.select(None, None, None, 1.03).linear.x == 0
    g.observe_manual(False, 1.04)
    assert g.select(None, None, None, 1.05).linear.x == 0
    g.observe_state('stopped', 1.06)
    g.observe_state('selecting', 1.07)
    g.observe_nav(cmd(.06), 1.08)
    g.observe_state('navigating', 1.09)
    g.observe_nav(cmd(.06), 1.10)
    assert g.select(None, None, None, 1.11).linear.x > 0


def test_speed_scale_scales_both_axes_and_preserves_curvature():
    gate = AutoCommandGate()
    cmd = Twist()
    cmd.linear.x, cmd.angular.z = .10, .40
    gate.observe_state('navigating', 1.0)
    gate.observe_nav(cmd, 1.0)
    out = gate.select(None, None, 'navigating', 1.01)
    assert out.linear.x == .10 and out.angular.z == .40
    gate.speed_scale = .5
    out = gate.select(None, None, 'navigating', 1.02)
    assert abs(out.linear.x - .05) < 1e-9
    assert abs(out.angular.z - .20) < 1e-9
    # 曲率（w/v）保持不变，转弯半径不会被倍率改变。
    assert abs(out.angular.z / out.linear.x - .40 / .10) < 1e-9


def test_gate_passes_commands_up_to_the_current_speed_envelope():
    """硬编码 0.10 曾把 0.16 m/s 的正常指令整帧丢弃。"""
    from geometry_msgs.msg import Twist
    from fwr_bringup.auto_command_gate import AutoCommandGate
    gate = AutoCommandGate()
    cmd = Twist()
    cmd.linear.x = .16
    gate.observe_state('navigating', 1.0)
    gate.observe_nav(cmd, 1.0)
    out = gate.select(None, None, 'navigating', 1.01)
    assert abs(out.linear.x - .16) < 1e-9
    cmd.linear.x = .19
    gate.observe_nav(cmd, 1.02)
    assert abs(gate.select(None, None, 'navigating', 1.03).linear.x - .19) < 1e-9


def test_boost_scales_straight_only_not_rotation():
    """×1.25 只提高直线速度；转向保持基速，避免堵转。"""
    from geometry_msgs.msg import Twist
    from fwr_bringup.auto_command_gate import AutoCommandGate
    gate = AutoCommandGate()
    gate.speed_scale = 1.25
    cmd = Twist()
    cmd.linear.x, cmd.angular.z = .10, .8
    gate.observe_state('navigating', 1.0)
    gate.observe_nav(cmd, 1.0)
    out = gate.select(None, None, 'navigating', 1.01)
    assert abs(out.linear.x - .10 * 1.25) < 1e-9
    assert abs(out.angular.z - .8) < 1e-9
    # 降速时两者一起降
    gate.speed_scale = .75
    out = gate.select(None, None, 'navigating', 1.02)
    assert abs(out.linear.x - .10 * .75) < 1e-9
    assert abs(out.angular.z - .8 * .75) < 1e-9


def test_boosted_linear_is_clamped_below_the_wheel_ceiling():
    """倍速后的线速度必须封顶（2026-11-30 起 = 巡航上限 0.30，不再另设 0.20）。

    0.18 × 1.25 = 0.225 现在**应该放行**（< 0.30）；0.26 × 1.25 = 0.325 才必须被削到 0.30。
    两条一起断言，既证明倍速生效、也证明封顶还在。
    """
    from geometry_msgs.msg import Twist
    from fwr_bringup.auto_command_gate import AutoCommandGate
    assert AutoCommandGate.MAX_BOOSTED_LINEAR == AutoCommandGate.MAX_LINEAR_MPM == 0.30

    gate = AutoCommandGate()
    gate.speed_scale = 1.25
    gate.observe_state('navigating', 1.0)
    cmd = Twist()
    cmd.linear.x = .18
    gate.observe_nav(cmd, 1.0)
    assert abs(gate.select(None, None, 'navigating', 1.01).linear.x - .225) < 1e-9

    gate = AutoCommandGate()
    gate.speed_scale = 1.25
    gate.observe_state('navigating', 2.0)
    cmd = Twist()
    cmd.linear.x = .26
    gate.observe_nav(cmd, 2.0)
    assert abs(gate.select(None, None, 'navigating', 2.01).linear.x - 0.30) < 1e-9


def test_cap_covers_nav_cruise_speed():
    """闸门上限必须 ≥ 导航巡航速度，否则前进指令被整帧丢弃（2026-11-29 现场）。

    那次现象：手机点开始导航 → 车原地转一下 → 停住不动；底盘日志
    `[tx] b'x' src=auto tgt=None`（收到的是零），controller_server 报
    `Failed to make progress`。根因是闸门把 > 0.20 的前进指令当非法值丢掉，
    而当天刚把导航提到 0.30。给上限和配置之间加一条硬约束，下次提速会直接红。
    """
    from pathlib import Path

    import yaml

    from fwr_bringup.auto_command_gate import AutoCommandGate

    root = Path(__file__).resolve().parents[1]
    data = yaml.safe_load((root / 'config' / 'real_nav2.yaml').read_text())
    cruise = data['controller_server']['ros__parameters']['FollowPath']['desired_linear_vel']
    smoothed = data['velocity_smoother']['ros__parameters']['max_velocity'][0]
    assert cruise <= AutoCommandGate.MAX_LINEAR_MPM
    # speed_scale = 1.0（不倍速）时按 MAX_LINEAR_MPM 放行，所以平滑器的上限
    # 也必须落在这个范围内；MAX_BOOSTED_LINEAR 只约束真倍速那条路（≤0.20）。
    assert smoothed <= AutoCommandGate.MAX_LINEAR_MPM
    # 导航巡航的天花板仍是 **0.30 m/s**（用户 2026-11-30 明确批准的上限）。
    # 抬到 0.40 的是**单轮包络**（给转弯留余量），不是线速度；两者别搞混。
    assert AutoCommandGate.MAX_LINEAR_MPM <= 0.30
    # 倍速上限不许超过巡航上限，否则 speed_scale>1 时反而把车压慢。
    assert AutoCommandGate.MAX_BOOSTED_LINEAR <= AutoCommandGate.MAX_LINEAR_MPM

    gate = AutoCommandGate()
    gate.observe_state('navigating', 1.0)
    cmd = Twist()
    cmd.linear.x = cruise
    gate.observe_nav(cmd, 1.0)
    # 0.14 s < command_timeout(0.15 s)，模拟 20 Hz 正常帧
    assert abs(gate.select(None, None, None, 1.14).linear.x - cruise) < 1e-9
