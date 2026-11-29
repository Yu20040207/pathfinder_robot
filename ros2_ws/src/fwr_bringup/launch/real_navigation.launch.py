"""Real mapping or saved-map localization plus Nav2; motion stays gated."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (ExecuteProcess, DeclareLaunchArgument,
                            TimerAction,
                            IncludeLaunchDescription)
from launch.conditions import IfCondition, UnlessCondition


from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from nav2_common.launch import RewrittenYaml

def _repo_root():
    """仓库根：从本文件**向上搜索**，符号链接安装/拷贝安装都成立。

    ⚠️ 原来写死 `Path(__file__).resolve().parents[4]`，只在 `--symlink-install`
    下才对（那时 __file__ 指向源码树）。2026-11-29 蓝牙部署时误用不带
    `--symlink-install` 的 `colcon build`，`install/fwr_bringup/share/.../launch`
    变成**真实拷贝** → parents[4] 算出 `.../install`，那里没有 `tools/` →
    工具脚本路径变空字符串 → `python3 ''` 当场崩 →
    `tf_gate_activate.py` 没跑 → `collision_monitor` 永远 unconfigured →
    手机端永远「等待安全链（碰撞监控）就绪」。
    """
    from pathlib import Path
    here = Path(__file__).resolve()
    for base in here.parents:                    # 严格：仓库根同时有 tools/ 和 ros2_ws/
        if (base / 'tools').is_dir() and (base / 'ros2_ws').is_dir():
            return base
    for base in here.parents:                    # 宽松：只要有 tools/
        if (base / 'tools').is_dir():
            return base
    return here.parents[4] if len(here.parents) > 4 else here.parent


def _watchdog():
    from pathlib import Path
    p = _repo_root() / 'tools' / 'chain_watchdog.py'
    return str(p) if Path(p).is_file() else ''


def _tf_gate():
    """激活碰撞监控的脚本；**找不到就抛异常**。

    以前返回空字符串 → `python3 ''` → 进程立刻死，日志只有一行
    `can't find '__main__' module`，现象却是"导航一直等待安全链"，很难查。
    """
    from pathlib import Path
    p = _repo_root() / 'tools' / 'tf_gate_activate.py'
    if not Path(p).is_file():
        raise RuntimeError(
            f'找不到 {p}：install 可能是拷贝安装（用 colcon build --packages-select '
            'fwr_bringup --symlink-install 重装，或确认仓库根下 tools/ 存在）')
    return str(p)


def _py():
    from pathlib import Path
    v = _repo_root() / '.venv' / 'bin' / 'python'
    import sys
    return str(v) if v.is_file() else sys.executable


def _late(period_s, *actions):
    """错峰启动（2026-11-25）。

    冷启动时 40+ 个节点同时向 DDS 注册，`/amcl/change_state` 应答会超时，
    lifecycle_manager 超时一次就**放弃且不重试** → map_server/amcl 永远 inactive、
    手机端「导航栈正在启动」不消失（11-25 08:37 现场）。
    非安全关键节点（探索器/后退让位/存档/标注）延后起，让生命周期激活
    在通信量最低的时候完成；实测正常启动只要 6 s。
    """
    return TimerAction(period=period_s, actions=list(actions))

def generate_launch_description():
    share = Path(get_package_share_directory('fwr_bringup'))
    nav2_share = Path(get_package_share_directory('nav2_bringup'))
    use_sim_time = LaunchConfiguration('use_sim_time')
    use_saved_map = LaunchConfiguration('use_saved_map')
    params = RewrittenYaml(
        source_file=str(share / 'config' / 'real_nav2.yaml'),
        root_key='',
        # 2026-11-02：用"官方结构、去掉 BackUp"的 BT。
        # - 空字符串 ≠ 默认，那是**空树**（目标 2 ms 失败）
        # - 直接用官方 XML 会因缺 /backup 动作导致 BT 加载失败
        param_rewrites={
            # 2026-11-04：改成可被 launch 参数覆盖（默认值仍是原来那个文件，
            # 不传参数时行为与之前完全一致）。建图专用 BT 通过 to_pose_bt_xml 传入。
            'default_nav_to_pose_bt_xml': LaunchConfiguration('to_pose_bt_xml'),
            # 2026-11-03 多点导航：穿过多个点用独立的 BT（ComputePathThroughPoses）。
            # 不指定的话 nav2 会用官方默认 BT，而它依赖 /backup 动作，我们没启用 →
            # 目标 2 ms 就失败（同一个坑 2026-11-02 已经踩过一次）。
            'default_nav_through_poses_bt_xml': str(
                share / 'behavior_trees' / 'real_navigate_through_poses.xml'),
        },
        convert_types=True,
    )
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        # 建图专用行为树（条件重规划，防中途改道）。默认 = 导航版，行为不变。
        DeclareLaunchArgument('to_pose_bt_xml',
                              default_value=str(share / 'behavior_trees' /
                                                'real_navigate_to_pose.xml')),
        DeclareLaunchArgument('lidar_port', default_value='/dev/serial/by-id/usb-Silicon_Labs_CP2102N_USB_to_UART_Bridge_Controller_e00aaf475431f111b7818c5f30d20014-if00-port0'),
        DeclareLaunchArgument('start_imu', default_value='true'),
        DeclareLaunchArgument('start_lidar', default_value='true'),
        DeclareLaunchArgument('use_saved_map', default_value='false'),
        DeclareLaunchArgument('start_rear_lidar', default_value='true'),
        # 2026-10-30：建图引擎可选 slam（slam_toolbox）或 carto（Cartographer）。
        # 离线 bag 回放对比结论：Cartographer 墙更实（87.7% vs 84%）、方向更一致（6° vs 13.5°）。
        DeclareLaunchArgument('slam_engine', default_value='slam'),
        # 2026-10-31：加载已有 pbstream 继续建图（空 = 从头建）
        DeclareLaunchArgument('load_state', default_value=''),
        # 自动建图时不需要 frontier_explorer（它抢发 /explore/state=stopped 会解除授权）
        DeclareLaunchArgument('start_explorer', default_value='true'),
        # 2026-11-05：后退让位（前方被挡 + 左右都 <0.5 m 时沿原路后退到够转弯）。
        # 默认 false，实车验证通过后再改默认值。
        # 2026-11-18 用户要求：双雷达到位后启用"沿原轨迹倒车"脱困。
        # 车尾安全由 rear_guard 用后雷达正后方扇区守着（不再是超声）。
        DeclareLaunchArgument('trail_reverser', default_value='true'),
        # 2026-11-18：碰撞监控会"active 但不再发布"（本机反复出现），
        # 一旦如此 /cmd_vel_auto_forward_filtered 静默 → 选择器判 no-command
        # → 车完全不动。看门狗交给 launch 托管，随栈启动/退出，不会像
        # 手工 nohup 那样被 ssh 会话带走。
        DeclareLaunchArgument('collision_watchdog', default_value='true'),
        # 2026-11-24：硬件层由常驻 fwr-base 起（见 real_base.launch.py）
        DeclareLaunchArgument('start_base', default_value='true'),
        # amcl（地图图片）或 slam（slam_toolbox localization + posegraph）
        DeclareLaunchArgument('localizer', default_value='amcl'),
        DeclareLaunchArgument('map', default_value=str(share / 'maps' / 'real_map_merged.yaml')),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(share / 'launch' / 'real_mapping.launch.py')),
            condition=IfCondition(PythonExpression(
                ["'", use_saved_map, "' != 'true' and '",
                 LaunchConfiguration('slam_engine'), "' != 'carto'"])),
            launch_arguments={'use_sim_time': use_sim_time,
                              'start_base': LaunchConfiguration('start_base'),
                              'lidar_port': LaunchConfiguration('lidar_port'),
                              'start_lidar': LaunchConfiguration('start_lidar'),
                              'start_imu': LaunchConfiguration('start_imu')}.items()),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                str(share / 'launch' / 'real_mapping_cartographer.launch.py')),
            condition=IfCondition(PythonExpression(
                ["'", use_saved_map, "' != 'true' and '",
                 LaunchConfiguration('slam_engine'), "' == 'carto'"])),
            launch_arguments={'use_sim_time': use_sim_time,
                              'lidar_port': LaunchConfiguration('lidar_port'),
                              'start_imu': LaunchConfiguration('start_imu'),
                              'load_state': LaunchConfiguration('load_state')}.items()),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(share / 'launch' / 'real_localization.launch.py')),
            condition=IfCondition(use_saved_map),
            launch_arguments={'use_sim_time': use_sim_time,
                              'lidar_port': LaunchConfiguration('lidar_port'),
                              'start_imu': LaunchConfiguration('start_imu'),
                              'map': LaunchConfiguration('map'),
                              'localizer': LaunchConfiguration('localizer'),
                              'start_rear_lidar': LaunchConfiguration('start_rear_lidar')}.items()),
        # Navigation lifecycle stays inactive until map/TF/scan/drive gates are verified.
        _late(5.0, Node(package='fwr_bringup', executable='trail_reverser',
             name='trail_reverser', output='screen',
             condition=IfCondition(LaunchConfiguration('trail_reverser')),
             parameters=[{'use_sim_time': use_sim_time}])),
        # 碰撞监控看门狗（同上）。用源码树里的 tools/chain_watchdog.py。
        # 2026-11-22：加 respawn —— 看门狗自己崩了以后**没人守安全链**
        # （现场：节点停在 inactive 40 分钟，手机端一直"等待安全链就绪"）。
        # 同时把 stdout 设成无缓冲，否则它的日志会卡在 4 KB 缓冲里，
        # journald 里一行都看不到（排查死了半天）。
        ExecuteProcess(
            cmd=[_py(), _watchdog()], output='screen',
            respawn=True, respawn_delay=5.0,
            additional_env={'PYTHONUNBUFFERED': '1'},
            condition=IfCondition(LaunchConfiguration('collision_watchdog'))
            if _watchdog() else IfCondition('false')),
        _late(5.0, Node(package='fwr_bringup', executable='frontier_explorer',
             name='frontier_explorer', output='screen',
             condition=IfCondition(LaunchConfiguration('start_explorer')),
             parameters=[str(share / 'config' / 'real_exploration.yaml'),
                         {'use_sim_time': use_sim_time, 'require_bridge_arm': True,
                          'static_map': use_saved_map}])),
        # 地图缝合：把 5~15 cm 的墙缝膨胀封住，供全局代价地图使用。
        # 2026-10-31 回归修复：原来只在建图模式启动，而静态层固定读 /map_sealed，
        # 导致导航模式下代价地图拿不到地图（只剩 5×5 m 滚动窗口，目标稍远就规划失败）。
        # 现在两种模式都启动这个中继。
        # 固定画布，与 real_nav2.yaml 全局代价地图的 width/height/origin 严格一致
        # （否则 StaticLayer 会跟着 /map_sealed 尺寸反复 Resizing → Smac 崩溃）
        Node(package='fwr_bringup', executable='map_seal', output='screen',
             parameters=[{'use_sim_time': use_sim_time,
                          # 2026-11-01：固定画布搬移有 bug（实测密封图与真实地图
                          # 0/201 对不上，导致代价地图里的墙在错误位置 → 规划穿墙）。
                          # 先改回直通：尺寸随地图，配合代价地图的固定窗口由静态层
                          # 自行对齐（静态层用地图自带 origin，天然正确）。
                          'fixed_width_m': 0.0,
                          'fixed_height_m': 0.0,
                          # 2026-11-01：手动地图有噪点和缝隙 → 先清噪点，再膨胀 2 格封缝
                          'min_cluster_cells': 4,
                          'dilate_cells': 1}]),
        # 启动后自动做一次全局雷达匹配并播种 AMCL（手动挪车/重启后的 kidnapped 恢复）。
        # slam localization 模式下每 2 分钟把地图（pgm/yaml + posegraph）存盘。
        # 2026-10-30：自动存档在建图模式下也要跑（原来只在 slam localization 模式），
        # 引擎名一起传下去：slam → /serialize_map + /save_map；carto → /write_state。
        _late(5.0, Node(package='fwr_bringup', executable='map_autosave', output='screen',
             condition=IfCondition(PythonExpression(
                 ["'", use_saved_map, "' != 'true' or '",
                  LaunchConfiguration('localizer'), "' == 'slam'"])),
             parameters=[{'use_sim_time': use_sim_time,
                          'engine': LaunchConfiguration('slam_engine'),
                          'map_name': str(share / 'maps' / 'real_map_2026-10-28'),
                          'period_s': 120.0}])),
        # 等 map/scan/地图坐标 TF 都就绪后自动激活导航生命周期，省掉手动 STARTUP。
        Node(package='fwr_bringup', executable='auto_activate_nav', output='screen',
             parameters=[{'use_sim_time': use_sim_time}]),
        # 持续保存 map→base 位姿，下次启动 slam localization 时自动作为起点。
        _late(5.0, Node(package='fwr_bringup', executable='pose_checkpoint', output='screen',
             parameters=[{'use_sim_time': use_sim_time}])),
        # 房间名以 RViz 文字标注显示；清空 maps/rooms.yaml 可关闭。
        _late(5.0, Node(package='fwr_bringup', executable='room_labels', output='screen',
             parameters=[{'use_sim_time': use_sim_time,
                          'rooms_file': str(share / 'maps' / 'rooms.yaml')}])),
        # 2026-11-18（第二次修正）：播种必须用 **360° 合并扫描**。
        # 之前为了绕开"贴墙率 57% < 60%"改成只用前雷达 200°，结果现场匹配到
        # 10 m 外的等分伪解（残差 0.038 比 360° 的 0.064 还低，搜索当然选它）。
        # 现在 57% 那个症状已经由两个根因修复解决（净空掩码 + 车体外参换算），
        # 360° 实测贴墙率 70% 可以通过，且视野越全越不会在长走廊里镜像歧义。
        Node(package='fwr_bringup', executable='auto_initial_pose', output='screen',
             parameters=[{'use_sim_time': use_sim_time,
                          'scan_topic': PythonExpression([
                              "'/scan_merged' if '",
                              LaunchConfiguration('start_rear_lidar'),
                              "' == 'true' else '/scan_mapping'"])}]),
        Node(package='fwr_bringup', executable='auto_command_gate',
             name='auto_command_gate', output='screen',
             parameters=[{'use_sim_time': use_sim_time}]),
        Node(package='fwr_bringup', executable='directional_safety_selector',
             name='directional_safety_selector', output='screen',
             # 2026-11-03：把判定原因打出来。以前它静默把指令清零，
             # 只能靠逐级抓话题才定位到是它在拦。
             additional_env={'FWR_SELECTOR_DEBUG': '1'},
             parameters=[{'use_sim_time': use_sim_time, 'scan_topic': '/scan'}]),
        # 2026-11-19：允许 respawn。看门狗三级恢复会杀掉这个进程，
        # 交给 launch 立刻拉起（约 3 s），比重启整个导航栈快 20 倍。
        Node(package='nav2_collision_monitor', executable='collision_monitor',
             name='collision_monitor_forward', output='screen',
             respawn=True, respawn_delay=3.0,
             parameters=[str(share / 'config' / 'real_collision_monitor_forward.yaml'),
                         {'use_sim_time': use_sim_time}]),
        # 2026-11-19：延迟 12 s 再激活碰撞监控。
        # 现场日志实证：栈刚起来时 odom→base_footprint 的 TF 还没填满缓冲，
        # 监控一激活就报
        #   `getTransform: laser_front->base_footprint, requested ...447.30
        #    但 buffer 最早 447.49`（Lookup would require extrapolation into the past）
        # 之后**再也不发布** /cmd_vel_auto_forward_filtered（active 但静默），
        # 看门狗去救，反而把 lifecycle_manager 的 bond 弄丢
        # （"SERVER collision_monitor_forward IS DOWN after 4000 ms"）。
        # 实测 odom→base_footprint 的 TF 要到 launch 后 ~13 s 才出现，
        # 12 s 仍然太早（日志：激活 963.66s，TF 最早 964.58s）。
        # 改成 25 s，等 EKF 稳定后再激活。
        # 2026-11-19 再改：25 s 仍是**刚好差 0.4 s** —— 实测激活时刻
        # 707.9 s、base_footprint→odom 的 TF 最早只到 708.3 s，
        # 监控第一次查变换就报 extrapolation，然后**执行器卡死不再发布**，
        # 车在原地停了 2 分 8 秒（用户反馈"到第一个航点中途卡了一下"）。
        # 40 s 给栈启动留足余量；万一还是太早，看门狗现在会直接重拉进程。
        # 2026-11-19：激活延后到 40 s（原来 25 s 时监控刚激活就查 tf，
        # 缓冲里还没有 1 秒前的数据 → extrapolation → 之后不发布，
        # 车在原地停 2 分钟）。这里恢复成 manager 自动 bringup，
        # 万一仍然静默，看门狗会直接重拉监控进程。
        # 2026-11-24：**不再用写死的 40 s 延迟**，改成"TF 真就绪了才激活"。
        # 40 s 是 2026-11-19 为了绕开 extrapolation 定下的（12→25→40 s，
        # 25 s 时实测仍只差 0.4 s），代价是每次重启导航都白等 25 秒
        # （Nav2 15 s 就绪、安全链却要 90 s）。
        # 现在：监控节点照旧立刻起来（unconfigured，不发指令），
        # `tools/tf_gate_activate.py` 等 `laser_front→base_footprint` 能在
        # now-1.0s 查到且连续 2 秒稳定（= 缓冲够深），再 configure+activate。
        # 实测 TF 在 launch 后 10~15 s 就稳 → 安全链可从 90 s 缩到 ~60 s，
        # 而且"active 但不发布"那种卡死不会再出现。
        # 注意：不再挂 lifecycle_manager_collision —— 激活由本脚本负责，
        # 进程挂了由 launch respawn + chain_watchdog 兜底。
        ExecuteProcess(
            cmd=[_py(), _tf_gate(),
                 '--node-name', 'collision_monitor_forward',
                 '--target-frame', 'base_footprint',
                 '--source-frame', 'laser_front'],
            output='screen', respawn=False,
            additional_env={'PYTHONUNBUFFERED': '1'}),
        # 2026-11-02 回退：不再常驻启动 auto_explore_state。
        # 它无条件每秒发 /explore/state='navigating'，与 explorer 自己的状态机
        # 打架 —— 发出去的目标 0.1 s 就被 "Client requested to cancel the goal"，
        # 表现为"一开始就结束"。状态仍由 explorer 在导航期间自己发布。
        # 2026-11-02：看门狗**不再放进导航栈**。
        # 实测它把 collision_monitor_forward 误判为 unknown，强行 deactivate->activate
        # 失败后监控进入坏状态，/cmd_vel_auto_safe 恒为 0、车完全不动 —— 比它要修的问题更糟。
        # 需要时手动起：python3 tools/chain_watchdog.py
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(nav2_share / 'launch' / 'navigation_launch.py')),
            launch_arguments={'use_sim_time': use_sim_time,
                              'params_file': params,
                              'autostart': 'false',
                              'use_composition': 'False'}.items()),
    ])
