import re
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parents[1]


def params(node):
    data = yaml.safe_load((ROOT / 'config' / 'real_nav2.yaml').read_text())
    return data[node]['ros__parameters']


def test_real_frames_speed_and_recovery_policy():
    controller = params('controller_server')
    shim = controller['FollowPath']
    assert controller['use_sim_time'] is False
    # 差速底盘允许原地旋转：Nav2 起步对准航向和小半径转弯都靠它。
    # 倒车仍关闭，旋转命令还要经方向选择器两路碰撞监控放行。
    assert shim['plugin'] == 'nav2_rotation_shim_controller::RotationShimController'
    assert shim['primary_controller'] == (
        'nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController')
    assert shim['rotate_to_heading_angular_vel'] <= 1.5
    assert shim['rotate_to_goal_heading'] is False
    assert shim['desired_linear_vel'] <= 0.30
    # 2026-10-31：方案 B（沿路径倒退）与车尾守卫冲突，已回退为 false。
    # 倒退只用于显式脱困动作；nav_reverse_ok 仍保留（作为那类动作的门槛），
    # 单测见 test_nav_reverse.py。
    assert shim['allow_reversing'] is False
    # 2026-11-29 17:2x 曾回退 0.30 → 0.20；**2026-11-30 10:0x 用户批准 B 方案回到 0.30**，
    # 前提是 ① auto 单轮包络 0.30→0.40（固件 MAX_WHEEL_MMPS 400）、② 曲率降速打开、
    # ③ 平滑器 ω 上限压到可行值 —— 三条缺一不可，下面逐条钉住。
    # ⚠️ 两道闸必须一致，否则平滑器会把控制器截断（2026-11-02 的旧坑）；
    # 另外 `auto_command_gate.MAX_LINEAR_MPM` 也必须 ≥ 这个值（丢弃式闸门，
    # 见 test_auto_command_gate.py::test_cap_covers_nav_cruise_speed）。
    assert shim['desired_linear_vel'] == 0.30
    assert params('velocity_smoother')['max_velocity'][0] == 0.30
    # 导航巡航天花板仍是 0.30（用户定），包络抬到 0.40 是给转弯留余量。
    assert shim['desired_linear_vel'] <= 0.30
    # 航向对准交给 Rotation Shim；RPP 再开 rotate_to_heading 会和它形成极限环
    assert shim['use_rotate_to_heading'] is False
    assert params('velocity_smoother')['max_velocity'][2] <= 1.5
    assert params('bt_navigator')['robot_base_frame'] == 'base_footprint'
    assert params('bt_navigator')['global_frame'] == 'map'
    assert params('behavior_server')['behavior_plugins'] == ['wait', 'spin']
    assert params('behavior_server')['max_rotational_vel'] <= 1.5
    assert params('velocity_smoother')['min_velocity'][0] == 0.0



def test_curvature_scaling_keeps_wheels_inside_envelope():
    """巡航速度 + 弯道降速后，单轮峰值必须永远不碰 auto 单轮包络。

    2026-11-30 现场：房间很窄时 RPP 要 ω=0.60~0.71 rad/s，而 v=0.20、包络 0.30 时
    可行角速度只有 (0.30-0.20)/0.1585 = 0.631 rad/s。超出的部分被
    `scale_velocity_to_wheel_limit` 按比例吃掉 → 外轮钉死 300、内轮 74、
    线速度一起被砍（日志 `[tx] b'v 82.9 300.0'`），看起来像「原地一轮飞转」。

    修法：打开 RPP 曲率降速，半径小于 min_radius 时按 r/min_radius 打折线速度。
    这里按“单轮峰值 = v·(1 + 0.1585/r)”逐半径验证，禁止再配出会撞包络的组合。
    """
    controller = params('controller_server')
    shim = controller['FollowPath']
    cruise = shim['desired_linear_vel']
    track = 0.317            # base_bridge_core track_m，换胎后必须同步改这里
    half = track / 2.0

    # 包络从 launch 里读（它才是 base_bridge 真正吃到的值），并从固件头文件读出硬上限
    # ——两头一起校验，任何一个漂了都会红。
    launch = (ROOT / 'launch' / 'real_mapping.launch.py').read_text()
    m = re.search(r"'nav_max_wheel_mps':\s*([0-9.]+)", launch)
    assert m, 'launch 里找不到 nav_max_wheel_mps（导航单轮包络）'
    envelope = float(m.group(1))
    fw = (ROOT.parents[2] / 'firmware' / 'esp32s3_base_control' / 'main' / 'control.h').read_text()
    fw_max = float(re.search(r'#define MAX_WHEEL_MMPS\s+([0-9.]+)f', fw).group(1)) / 1000.0
    assert 0.30 < envelope <= fw_max, f'包络 {envelope} 必须 ≤ 固件 {fw_max}'

    assert shim['use_regulated_linear_velocity_scaling'] is True
    assert shim['regulated_linear_scaling_min_radius'] == 0.6
    assert 0.0 < shim['regulated_linear_scaling_min_speed'] <= cruise
    # 两道线速度闸必须和巡航一致（否则平滑器/闸门截断）
    smoother = params('velocity_smoother')
    assert smoother['max_velocity'][0] == cruise
    # ω 上限必须是 v=巡航、包络下界时的可行角速度：超过它 base_bridge 就会砍 v，
    # 也就是 2026-11-30 09:11「外轮 300、内轮 74」的成因。
    feasible_w = (envelope - cruise) / half
    assert smoother['max_velocity'][2] <= feasible_w + 1e-9, (
        f'ω 上限 {smoother["max_velocity"][2]} 超过可行值 {feasible_w:.3f}')
    assert smoother['min_velocity'][2] == -smoother['max_velocity'][2]

    def peak_wheel(radius):
        v = cruise
        if radius < shim['regulated_linear_scaling_min_radius']:
            v = max(shim['regulated_linear_scaling_min_speed'],
                    cruise * radius / shim['regulated_linear_scaling_min_radius'])
        return v * (1.0 + half / radius)

    # 0.15~5 m 逐 1 cm 扫一遍：全范围都不许超过包络
    radii = [0.15 + 0.01 * i for i in range(int((5.0 - 0.15) / 0.01) + 1)]
    worst = max(peak_wheel(r) for r in radii)
    assert worst <= envelope + 1e-9, f'最坏单轮峰值 {worst:.3f} 超包络 {envelope}'
    # 没有降速时 0.26 m 的弯必然撞包络（证明这个开关不是可选项）
    assert cruise * (1.0 + half / 0.26) > envelope


def test_costmaps_use_real_lidar_and_no_voxel():
    data = yaml.safe_load((ROOT / 'config' / 'real_nav2.yaml').read_text())
    for name, frame in [('local_costmap', 'odom'), ('global_costmap', 'map')]:
        costmap = data[name][name]['ros__parameters']
        assert costmap['use_sim_time'] is False
        assert costmap['robot_base_frame'] == 'base_footprint'
        assert costmap['global_frame'] == frame
        # 局部代价地图保留障碍层：实时动态障碍在这里处理
        assert 'inflation_layer' in costmap['plugins']
        assert 'voxel_layer' not in costmap['plugins']
        assert costmap['footprint']
    local = data['local_costmap']['local_costmap']['ros__parameters']
    assert 'obstacle_layer' in local['plugins']
    assert local['obstacle_layer']['scan']['topic'] == '/scan_mapping'


def test_global_costmap_marks_obstacles_only_near_field():
    """2026-11-29 事故：全局层用 2.5 m 实时扫描标障碍，位姿一漂就长出"幽灵墙"。

    现场：AMCL 位姿漂 1.0 m / 12° → 实时扫描被按错位姿标进全局代价地图 →
    `no valid path found` ×5 → `spin` 恢复 ×5（左右轮反向）→ 旋转再带偏位姿。
    位姿误差随距离线性放大：12° 偏航在 1.2 m 处差 25 cm、2.5 m 处差 52 cm、3 m 处差 63 cm。

    所以**保留障碍层（要能绕开突然出现的人/箱子）但只标近场**：1.2 m 标记 / 1.5 m 射线。
    改回 2.5 m 会把事故请回来；关掉则丢掉绕行能力（车只在 front_stop 前干等）。
    """
    data = yaml.safe_load((ROOT / 'config' / 'real_nav2.yaml').read_text())
    glob = data['global_costmap']['global_costmap']['ros__parameters']
    layer = glob['obstacle_layer']
    assert layer['enabled'] is True, '关掉全局障碍层 → 突然出现的障碍无法绕行'
    for source in ('scan', 'scan_rear'):
        # raytrace 必须 ≥ 标记距离，否则刚标上的格子会被同一条射线清掉
        assert layer[source]['obstacle_max_range'] <= 1.2
        assert layer[source]['raytrace_max_range'] <= 1.5
        assert layer[source]['raytrace_max_range'] >= layer[source]['obstacle_max_range']
        assert layer[source]['marking'] is True
    # 局部层必须继续吃实时扫描（近场安全不能丢）
    local = data['local_costmap']['local_costmap']['ros__parameters']
    assert local['obstacle_layer']['enabled'] is True
    assert local['obstacle_layer']['scan']['topic'] == '/scan_mapping'


def test_recovery_spin_is_slow_enough_for_amcl():
    """恢复旋转不能比雷达位姿更新还快（2026-11-29 漂移事故）。"""
    behavior = params('behavior_server')
    assert behavior['max_rotational_vel'] <= 0.5
    assert behavior['min_rotational_vel'] <= behavior['max_rotational_vel']


def test_global_costmap_keeps_obstacle_layer_with_periodic_clearing():
    """全局代价地图必须保留障碍层（否则新障碍不会被绕行）。

    2026-11-05：为了消除"幽灵障碍"曾去掉它，结果路上突然出现的障碍物不会被规划器看到，
    车只会被 front_stop 停住干等。改成：保留障碍层 + 周期性清空（见 frontier_explorer
    的 costmap_clear_period_s）来抑制陈旧标记。
    """
    data = yaml.safe_load((ROOT / 'config' / 'real_nav2.yaml').read_text())
    glob = data['global_costmap']['global_costmap']['ros__parameters']
    assert 'obstacle_layer' in glob['plugins']
    assert 'inflation_layer' in glob['plugins']
    assert glob['obstacle_layer']['scan']['topic'] == '/scan_mapping'


def test_real_launch_keeps_motion_gated_and_one_slam_owner():
    source = (ROOT / 'launch' / 'real_navigation.launch.py').read_text()
    assert 'navigation_launch.py' in source
    assert 'bringup_launch.py' not in source
    assert 'real_mapping.launch.py' in source
    assert "'motion_enabled': False" in (ROOT / 'launch' / 'real_mapping.launch.py').read_text()
    assert 'gazebo' not in source.lower()
    assert "DeclareLaunchArgument('use_sim_time', default_value='false')" in source


def test_real_navigation_can_use_saved_map_localization_instead_of_slam():
    source = (ROOT / 'launch' / 'real_navigation.launch.py').read_text()
    assert "DeclareLaunchArgument('use_saved_map', default_value='false')" in source
    assert 'real_localization.launch.py' in source
    assert 'UnlessCondition' in source
    assert 'IfCondition' in source
    assert "'map': LaunchConfiguration('map')" in source


def test_real_behavior_trees_recover_without_reverse():
    """Card recovery turns in place; reversing stays off until rear sensing is validated."""
    for name in ('real_navigate_to_pose.xml', 'real_navigate_through_poses.xml'):
        tree = (ROOT / 'behavior_trees' / name).read_text()
        assert '<BackUp' not in tree
        assert '<FollowPath' in tree
        assert '<RecoveryNode' in tree
        assert '<Spin' in tree
        # 路径保持：只有路径失效/目标更新时才重规划，避免左右绕行路线抖动。
        # 单次恢复转向必须有界（60° 左右），不能整圈快转。
        import re
        spin_dist = float(re.search(r'<Spin spin_dist="([0-9.]+)"', tree).group(1))
        assert spin_dist <= 1.6


def test_real_rviz_uses_guarded_two_point_panel_without_direct_goal_tool():
    rviz = (ROOT / 'config' / 'real_localization.rviz').read_text()
    assert 'fwr_rviz_nav/RealTwoPointNavPanel' in rviz
    assert 'rviz_default_plugins/PublishPoint' in rviz
    assert '/two_point_preview_path' in rviz
    assert '/two_point_markers' in rviz
    assert 'nav2_rviz_plugins/GoalTool' not in rviz


def test_lookahead_at_cruise_damps_steering_lag():
    """巡航前视必须 ≥0.60 m，否则固件加速滞后会把转向环拖成左右极限环。

    2026-11-30 长走廊现场（0.30 m/s）：
      * `/cmd_vel_nav` → `/wheel/odom` 互相关峰值滞后 **0.45 s**；
      * 36% 的采样里单轮加速度钉在固件 `ACCEL_MMPS2 = 150 mm/s²` 上（加速一侧被卡）；
      * 前视只有 `0.30 × 1.5 = 0.45 m` 时转向增益 `2v/L = 1.33 /s` →
        右打死 0.5 rad/s 转 34°、再左打死转回来，**±17°、周期约 2.5 s** 的摆。
    真正生效的前视是 `clamp(v × lookahead_time, min_lookahead_dist, max_lookahead_dist)`，
    `lookahead_dist` 在 `use_velocity_scaled_lookahead_dist: true` 时**不生效**，
    所以这条约束必须写在 `lookahead_time` 上（回归时别再只改 lookahead_dist）。
    """
    p = params('controller_server')['FollowPath']
    assert p['use_velocity_scaled_lookahead_dist'] is True
    cruise = p['desired_linear_vel']
    look = min(max(cruise * p['lookahead_time'], p['min_lookahead_dist']),
               p['max_lookahead_dist'])
    assert look >= 0.60, f'巡航前视只有 {look:.2f} m，转向增益过高会在直道上左右摆'
    assert look <= p['max_lookahead_dist']
    # 低于 1.8 等于回到 0.45 m 的老增益；高于 2.6 窄房间会明显切内弯
    assert 1.8 <= p['lookahead_time'] <= 2.6


def test_global_planner_is_theta_star_with_sane_weights():
    """全局规划器必须是 Theta*（2026-11-30 起），且权重参数写全。

    实测（车不动、只算路径）：同一条**代价全 0**的直走廊（弦 10.04 m），
      横向偏差峰峰 Smac2D **0.73 m** / NavFn 0.35 / **Theta* 0.12**；
      绕行比 1.019 / 1.012 / **1.002**。手机上看就是「两点能直连却画成弯弧」。
    换成 Theta* 是修这个形态的唯一有效手段（平滑权重、Smac 代价权重实测全部无效）。
    """
    p = params('planner_server')
    assert p['planner_plugins'] == ['GridBased']
    g = p['GridBased']
    assert g['plugin'] == 'nav2_theta_star_planner/ThetaStarPlanner', \
        '有人把全局规划器换回去了？换之前先读这条的注释（会复现长走廊左右摆）'
    assert g['how_many_corners'] == 8, '4 邻域在窄房间明显更容易 no valid path'
    assert g['allow_unknown'] is False, '未知区当障碍，别让规划穿没扫到的墙'
    # 代价构成必需项，缺了 Theta* 会用默认值且难排查
    for k in ('w_euc_cost', 'w_traversal_cost', 'w_heuristic_cost'):
        assert k in g, f'缺参数 {k}'
    assert 1.0 <= g['w_traversal_cost'] <= 5.0, '穿行代价太小会贴墙，太大容易在窄处失败'
