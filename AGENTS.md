# AGENTS.md — 四轮机器人二代

本文件是给 AI 编码代理和新同事的“开工说明”，DSH / Codex 等会在会话开始时自动加载。
**这里只放长期有效的规则、入口和当前快照；一次性的排查过程写到 `docs/AGENT_LOG.md`，计划进度写到 `.superpowers/sdd/<plan>/progress.md`。**

## 1. 项目速览

- ROS 2 Humble + Python 3.10（项目虚拟环境 `.venv/`）+ ESP-IDF。
  **实机主控 = Intel i5-13500H 迷你主机（x86_64 / 16 线程 / 15 GB / Ubuntu 22.04.5），不是 Jetson**
  （2026-11-20 实测；此前文档里的 Jetson Orin Nano Super 计划已作废，仅作历史参考）。
- 主工作区 `ros2_ws/`：`fwr_bringup`、`fwr_voice`、`fwr_navigation`、`fwr_imu`、`fwr_interfaces`、`fwr_vision`、`fwr_attendance`。
- 实机：ESP32-S3 底盘控制、DM-IMU-L1、RPLIDAR C1、HP60C 相机；固件在 `firmware/`。
- 当前分支 `codex/real-nav2-imu-turn`，工作区可能有很多未提交/未跟踪改动。**不要用 `git checkout`、`git reset`、`git clean` 清掉别人的工作。**
- `README.md` 部分段落早于实机进展（例如“尚未安装 Nav2”）；**以 `docs/AGENT_LOG.md` 最新条目为准**。

## 1.5 📡 实机地址：用 `fwr-n305.local`，不要写死 IP（2026-11-24 更新）

- 实机 DHCP 地址**会变**：2026-11-24 从 `192.168.0.20` 变成 **`192.168.0.24`**，
  旧的 `.20` 已经没人（ARP `INCOMPLETE`）→ SSH 直接 `No route to host`，
  但**车其实一直开着**（手机走云端 MQTT 连得上，跟 LAN IP 无关）。
- **一律用 mDNS 名字**（开发机实测可解析）：

  ```bash
  ssh -i ~/.ssh/fwr_n305 manbaout@fwr-n305.local
  ```

  连不上时先 `getent hosts fwr-n305.local` 看解析结果，**不要**去猜 `.20/.24`。
- 查当前地址：`ip neigh | grep -i 70:9c:d1` 或 `avahi-resolve -n fwr-n305.local`。
### 📶 4G 无线网卡（Quectel EC200A-CN + 中国移动卡 `cmnet`，2026-12-02 实机验证）

- 硬件：USB 4G 模块 **Quectel EC200A-CN**（USB ID `2c7c:6005`），插上后：
  - **真正的数据通道是 `ppp0`**（NetworkManager 用 pppd 拨号），地址是运营商 CGNAT `10.x.x.x`；
  - 模块另外还暴露一个 **RNDIS 网口 `enx020c29a39b6d`**（`192.168.43.100/24`，网关 `192.168.43.1`）——
    **它不通外网，别当成 4G 数据口去测**（ping 公网 100% 丢包是正常的）。
- 连接配置（`nmcli con show 4g`）：类型 `gsm`、设备 `ttyUSB5`、**APN `cmnet`（中国移动）**、
  `ipv4.route-metric 700`、`ipv6.method ignore`、`autoconnect 是`。
  - **metric 700 > WiFi 的 600** → 正常是 **WiFi 优先、4G 备用**；WiFi 断了 4G 自动接管（默认路由本来就有）。
  - 切"4G 主用"只需把 metric 改到 50（`sudo nmcli con mod 4g ipv4.route-metric 50` + 重拨）。
  - ⚠️ **APN 是随卡走的**：移动卡必须 `cmnet`（原广电卡用 `cbnet`）。
    换卡后**只改 SIM 不改 APN** 会表现为「注册 `home`、信号正常、`ppp0` 拿得到 IP、但零回包」，
    很容易被误判成"卡没开通"（2026-12-02 换卡现场就是先卡在这一步）。
- 🗓 **换卡记录**：2026-11-25~12-01 用**中国广电**（PLMN 46015，APN `cbnet`）；
  12-01 欠费充值后**未复机**（18 h 仍 `idle`、扫网三家 `forbidden`、pppd `Sent 664054 received 0`），
  12-02 用户换成**中国移动卡**（IMSI `460044952434034`、PLMN 46004 / `CMCC`）→ 改成 `cmnet` 后**一次拨通**。
- 实测（**2026-12-02 11:20–11:33，中国移动卡 + `cmnet`，换卡后首次拨通**）：
  - 注册 `home`、附着 `attached`、信号 **60%**；`ppp0` 在 `nmcli con up` 后 **10 s 内**拿到 `10.11.156.26`；
  - `ping 223.5.5.5` **4/4 收到**、平均 **94 ms**（89~106 ms）；单次 20 发曾见到 **10% 丢包**、随后 30 发 0%、
    RTT P90 约 150~240 ms → 抖动比 WiFi 大，别拿"偶发丢包"当故障处理；
  - 公网出口 **223.68.5.226**（移动落地）；HTTP 200 / 0.25 s；
  - **下行 3.64~3.81 Mbps**（`__down` 5 MB ×2）、**上行 0.47 / 1.18 / 0.94 Mbps**（1 MB ×3，取中位 **≈0.94**）；
  - 云端端口走 4G：**80 / 8081 都是 200**（1883 是 MQTT 非 HTTP，`curl` 拿 000 属正常）。
  - ⚠️ **结论：下行够、上行只够 `eco`（0.85~1.02 Mbps）**，`low` 高清档（2.9~3.0 Mbps）**在 4G 上跑不动**。
    页面已按 `navigator.connection` 自动选 `eco`，别在 4G 上手动切"高清"。
- 实测（2026-11-25 10:05，广电卡充值后）：
  - 公网出口 IP **223.160.231.129**（移动落地）；`ping 223.5.5.5` **10/10 收到**、**平均 53 ms**（38~65 ms）；
  - 下载 **343 KB/s ≈ 2.7 Mbps**（`speed.cloudflare.com` 1 MB）→ 够 MQTT + 480p MJPEG(2.1 Mbps)，但没余量；
  - 云端端口走 4G：**MQTT 1883 握手 61 ms**、**80 端口 HTTP 200**、8081 握手 54 ms；
    8444 不通是**正常的**（云端只在本机反代，不对外）。
- ⚠️ **充值/开通后必须重拨 + 等策略同步**：本次充值后第一次重拨仍**零回包**（发送 420 B、回包 0），
  等约 **60 s** 再 `nmcli con down 4g && nmcli con up 4g` 后才通。
  诊断"通没通"看 `ppp0` 的收发计数差（见 `docs/AGENT_LOG.md` 2026-11-25 条）。
- ⚠️ **"能拨号"≠"能用"，但"APN 对不对"要先确认**：广电卡试过 `cbnet` / `cbn` / `gdnet`
  三个都能拨上、还各拿到不同 IP（卡没流量时三个都是零回包）；
  而**换运营商后 APN 必须跟着换**（移动 `cmnet` / 电信 `ctnet` / 联通 `3gnet`），
  不然会出现「注册 `home`、`ppp0` 有 IP、零回包」这种最容易误判的状态（2026-12-02 实测）。
  判据永远是 `ppp0` 的收发计数差 + ping 回包，不是 `nmcli` 说 "successfully activated"。
- 🔀 **WiFi ↔ 4G 切换实测（2026-11-25 10:26，`nmcli radio wifi off` 强制断）**：
  - **WiFi 断 → 默认路由到 4G：0.16 s；能上网：0.21 s**（ppp0 默认路由本来就在，切的是优先级）
  - **WiFi 恢复 → 重新成为默认路由：4.20 s**
  - **车端 MQTT：断链在 keep-alive 超时后才被发现（约 45 s），发现后重连只用 1.1 s**
    → 用户感知是"WiFi 断了大约 45 秒后，云端才看到掉线，然后 1 秒恢复"
  - 延迟：WiFi 平均 15~19 ms（抖动 0.3~9.8 ms）、4G 平均 **47~60 ms**（mdev 6~12 ms，偶发 190~660 ms 尖刺）
  - 吞吐：4G 下载 **≈434 KB/s（3.5 Mbps）**（清华镜像 3 MB / 6.9 s）；一次早先测得 343 KB/s
- ⚠️ **4G 模块的 RNDIS 网口会抢默认路由（2026-11-25 实测踩到，必须处理）**：
  `enx020c29a39b6d`（192.168.43.100，网关 192.168.43.1）**metric 20100，比 ppp0 的 20700 更优**，
  所以 WiFi 一断、默认路由就落到这个**不通外网**的网口上 → 云端 MQTT keep-alive 超时、车"失联"。
  现场测法：`ip route get 223.5.5.5` 看 `dev` 是 `ppp0` 还是 `enx020c29a39b6d`。
  临时处理（运行时，重启/重插会回来）：`sudo ip route del default via 192.168.43.1 dev enx020c29a39b6d` +
  `sudo ip link set enx020c29a39b6d down`。永久修复待做（systemd oneshot 或 NM unmanaged）。
- ⚠️ **4G 链路会静默死亡，需要"重新注册 + 重拨"**（2026-11-25 一小时内 3 次）：
  症状是 `ppp0` 还在、MM 显示 connected，但 `registration: idle`、`packet service: detached`、回包 0。
  自愈顺序：`sudo mmcli -m <idx> --3gpp-register-home` → `nmcli con down/up 4g`，
  实测**一次自愈 ~93 s**（含 40 s 轮询）。另外 dmesg 10:56 有
  `usb 3-1.3.3: device descriptor read/all, error -71` 并伴随重新枚举 →
  **模块挂在"根 hub → hub1 → hub2"两级级联 hub 上（与相机、双雷达同一总线）**，供电/信号存疑，
  建议换到主机**直连 USB 口**再评估稳定性。
- 🛠 **4G 备份链路自动维护（2026-11-25 上线，`fwr-4g-net.timer`）**：
  - 脚本 `tools/fwr_4g_net.py`（实机 `/usr/local/bin/fwr_4g_net.py`），单元在 `deploy/systemd/`：
    `fwr-4g-net.service`（oneshot）+ `fwr-4g-net.timer`（开机 40 s 后、之后每 **60 s** 一轮）。
  - **每轮做两件事**：① 清掉 RNDIS 抢路由并 `ip link set ... down`；② 4G 健康检查/自愈。
  - **自愈门槛**：默认路由就在 ppp0（4G 是唯一在用链路）→ 1 轮（~8 s）就动手；
    4G 只是备用 → 连续 **3 轮**（~3 分钟）才动手（避免一次 20 s 闪断就重拨）。冷却 **300 s**。
  - **三级恢复**（现场实测只有前两级救得回来）：
    ① `nmcli con down/up 4g` → ② 射频复位 `mmcli --disable/--enable/--3gpp-register-home` +
    再 `nmcli up` → ③ USB 重新授权（`/sys/bus/usb/devices/<按 2c7c:6005 找>/authorized` 0→1，半小时最多一次）。
  - 实测（2026-11-25）：① 静默死亡 → 检测到恢复 **33 s**；② 手动 `nmcli con down 4g` →
    下一轮 **60 s 内拉起、2 s 后可用**；③ 人为造 RNDIS 默认路由（`via 192.168.43.1 metric 20100 onlink`）
    → 脚本删路由 + 网口 DOWN，`ip route show default` 只剩 wlo1 和 ppp0。
  - ⚠️ **脚本里所有命令都带 `LC_ALL=C`**：车机是中文 locale，`nmcli` 会把 `yes` 输出成「是」、
    `mmcli` 状态也会被翻译。另外 `nmcli -f` 的字段名是 **`connection.autoconnect`**
    （写成 `autoconnect` 直接 `invalid field`，会让脚本每轮都以为用户关了自动连接）。
  - ⚠️ **不要用 `pkill -f fwr_4g_net.py` 清理进程**：`pkill -f` 会匹配到你自己那条 ssh 命令行
    （它含脚本名）→ 把会话一起杀掉。用 `sudo systemctl stop fwr-4g-net.service`。
  - ⚠️ **ModemManager 的状态在 PPP 会话期间不可信**：实测 `registration: idle`、
    `packet service: detached`、`signal quality: 0% (cached)` 时 ppp0 照样能 ping 通。
    **判据只能是 ppp0 的实际回包**，别拿 MM 字段当"能用/不能用"的依据。
- ⚠️ 截至 2026-11-25：`jccontrol.xyz:443` 的 TLS **WiFi 和 4G 都会 reset**（与 4G 无关，是云端 443 自身的问题，
  待单独查）；走 80 端口正常。
- 云端视频地址**不写死 IP**：`/etc/systemd/system/jc-api.service.d/media.conf` 里
  `JC_MEDIA_HOSTS='{}'`（自动用状态里的 `lan_ip`）；写死 IP 会在换地址后视频打不开。
- 🌍 **异地看画面 = 车端主动中继（2026-11-25 上线）**
  - 局域网直连仍走 `/media` 的 `url`（机器人 `lan_ip:8081`，**最快**，24~54 ms）；
    异地（4G / 别的 WiFi）走 `remote`：同源 `/api/devices/<id>/stream`，
    由车端 `fwr-media-relay` 主动拨出到 `/ws/media/<id>`，云端 jc-api 逐帧转发。
  - **`.local` 那一套只适合开发机**；手机在任何网络都能控制（控制走云 MQTT），
    只有画面曾经是"同 WiFi 限定"，现在两种情况都能看。
  - ⚠️ **域名 `jccontrol.xyz` 在大陆不可用**：80 端口被 nginx **301 跳 https**、
    443 **TLS reset**、WS/API 还会被阿里云「未备案」拦截页挡（`Server: Beaver`，403）。
    同一台机器用**公网 IP** `http://8.163.69.109/...` 正常。所以车端单元里
    `MEDIA_RELAY_CLOUD=ws://8.163.69.109/ws/media`，页面也用 IP。
  - 中继走 `?profile=low` 档，同 WiFi 直连仍是 480 宽 20 fps。`--low-width/--low-fps/--low-quality`
    可调，且**有人看才转码**（`FrameHub.attach_low`），并且分身是从**原始 640 JPEG**
    自己缩放（`publish_jpeg(source=...)`），少一代 JPEG 损失。
    **当前是「单台优先画质」档（2026-11-25 用户要求）**：`--low-width 480 --low-fps 15 --low-quality 65`
    → 主摄 **15.4 fps / 480×360 / 2.32 Mbps**、广角 16.6 fps / 3.39 Mbps；首帧 102 ms（局域网 44 ms）。
    帧间隔 P90 中继 74 ms vs 直连 77 ms → **逐帧透传、不攒帧**。
    ⚠️ **上到 5 台必须回调**（云端出网 16.8 Mbps；旧 320 宽档是 1.06/0.82 Mbps，
    5 台 ≈5.5 Mbps 才安全）。另：**4G 上行实测只有 ~3.5 Mbps**，所以异地广角（3.39）在 4G 上会顶格。
    ⚠️ `handle_stream` 的轮询是 **5 ms**（原来 20 ms，每帧白等 10 ms）；页面切中继的门限是
    **1.5 s**（局域网 1.5 s 没出图才切，异地出画快 1 秒）。
  - 📶 **手机 4G 卡顿 → 弱网档 `eco`（2026-11-25 上线，已验证链路/未验证真机观感）**
    - 根因实测：**码率超过链路带宽，延迟会被 TCP 缓冲堆到几秒**。本机端到端复现：
      链路限 1200 kbps 时 480p 档延迟 **809 ms 中位 /1395 ms P90**；换 320p 档 **1 ms**。
    - 两档并存（车端各一个分身，**有人看才编**，互不打断）：
      `low`（高清）= 480 宽 15 fps q65 ≈ **2.9~3.0 Mbps**；
      `eco`（流畅）= 320 宽 10 fps q55 ≈ **0.85~1.02 Mbps**。
    - 槽位协议：**槽位 = 通道(0 主摄/1 广角) + 档位偏移(0 高清 / 2 流畅)**，
      云端 `media_slot()` 与车端 `media_relay.slot_of()` 必须一致；上行仍是 1 字节槽位头。
      ⚠️ 同一通道的两档**必须能同时在拉**（两台手机一 WiFi 一 4G），别合并成"当前档"。
    - 页面默认自动：`navigator.connection` 报 cellular/saveData/2g/3g → 流畅；
      **iOS 拿不到 → 当弱网**（宁卡勿糊）；左上角 `#camQuality` 可手动「高清/流畅」。
    - 切摄像头**必须先重取令牌**（观看令牌 180 s，旧令牌 401 → 黑屏，云端日志实锤 3 次）。
    - ⚠️ 广角分身的抽帧分母要写 **`min(相机到达, 本线程目标)`**：写相机 30 而线程自己只发 20 时，
      分身按 30 当分母 → 配 15 实际出 17~27 fps（2026-11-25 实测）。
    - 回归：`tests/test_mjpeg_wide_camera.py::test_two_low_profiles_are_independent_sinks`、
      `tests/test_media_relay.py::test_slot_roundtrip`、
      `tests/test_cloud_media_relay.py::test_media_slot_maps_cam_and_profile`、
      `tests/test_page_remote_media.py::test_page_has_two_remote_quality_tiers`。
      `tools/check_media_relay_e2e.py --profile eco --read-kbps 1200` 是弱网复现口。
    ⚠️ **两个"分身"专有坑**（踩过，别再引入）：
    ① `FrameHub.has_clients()` **必须把分身观众算进去**——广角线程靠它决定"没人看就停流"，
       只数自己的连接会让广角 low 档**只出 1 帧就断流**（观众在等、相机被关，互锁）；
    ② 抽帧**必须用 `decimate_step()` 累加器**，且分母优先用采集线程写的 `hub.source_fps`
       （窗口实测值在"刚恢复取流"时掺着暂停期 1 帧/秒的旧样本 → 配 12 实际出 19.9）。
  - 并发上限 `JC_MEDIA_MAX_CLIENTS=6`；观看令牌是**独立短时令牌**（180 s，
    `kind=stream` + 绑定 device），**登录令牌不能当观看令牌用**。
  - 自检：`GET /api/media/health`（在线设备、观看路数、累计帧/字节）；
    本机端到端 `tools/check_media_relay_e2e.py`（需 fastapi/httpx venv）。
  - ⚠️ 三层里任何一层缓冲都会把 150 ms 变几秒：云端显式 `X-Accel-Buffering: no`、
    每通道只留最新 1 帧、`asyncio.Queue(maxsize=2)`。别改成"攒一批再发"。
  - 回归：`tests/test_media_relay.py`（20）、`tests/test_cloud_media_relay.py`（11）、
    `tests/test_page_remote_media.py`（6）。

## 2. 开工顺序（每次任务都做）

1. `git status --short` + `git log --oneline -5`：确认现状，不要假设“上次已经提交”。
2. 读 `docs/AGENT_LOG.md` **最后 2–3 条**（`tail -100 docs/AGENT_LOG.md`），不要整篇读；重点是“已验证/未验证/当前运行状态”。
3. 若任务属于某个计划：读 `.superpowers/sdd/<日期-计划名>/progress.md` 和对应 `docs/superpowers/plans/*.md`。标为 `complete` 的任务不要重做，除非出现新证据。
4. 先 `grep` / `glob` 定位，再按行范围 `read`；不要通读 `build/`、`install/`、`log/`、`.venv/`、`ascam_ros2_ws/third_party/`、`data/`、`models/`。
5. 涉及实机时先查 `ls /dev/serial/by-id/`、`ps -ef | grep -E 'ros2|sllidar|dm_imu|base_bridge'`；不要重复启动同一节点。

## 3. 当前已验证快照（2026-11-21）

> **主控硬件（2026-11-20 实测，取代旧的 Jetson 说法）**
> - CPU：Intel Core i5-13500H（13 代，12 核 16 线程，最高 4.7 GHz），内存 15 GB，Ubuntu 22.04.5 x86_64
> - **没有** `nvpmodel` / `jetson_clocks` / `/etc/nv_tegra_release` —— 不是 Jetson 平台
> - CPU governor = **powersave**（省电降频）；`/sys/.../cpu0/cpufreq/scaling_governor`
> - 后果：建图时 `slam_toolbox` 报 `options.num_threads: 50 exceeds maximum 16`，Ceres 占满核，
>   前雷达 `sllidar_node` 出现过 2.6~3.0 s 静默（进程活着、USB 无断开），由 `fwr-lidar-watchdog` 杀掉重拉。

- **雷达：前后双雷达（2026-11-18 起，实机在跑）**
  两只都是 RPLIDAR C1、460800、`scan_mode Standard`、10 Hz，全部用 **by-id** 路径
  （`/dev/ttyUSB*` 会因插拔/复位重新枚举，**不要写死编号**）：

  | 位置 | 节点 | frame | 话题 | by-id 尾段 |
  | --- | --- | --- | --- | --- |
  | 车头 | `sllidar_node` | `laser_front` | `/scan` | `e00aaf475431...` |
  | 车尾 | `sllidar_node_rear` | `laser_rear` | `/scan_rear` | `14da82d39131...` |

  - 安装位（`description/fwr_chassis_demo.urdf`）：前 `xyz=(0.21, 0, 0.0425)` rpy yaw **π（倒装 180°）**；
    后 `xyz=(-0.229, 0, 0.0425)` rpy yaw **0**
  - 两路各经 `scan_mapping_filter` 遮罩 **±80°**（车身自击段）→ 每路有效 **200°**；
    前保 base_link ±100°、后保 80~280°，**并集 360°**
  - `scan_merger` 合成 **`/scan_merged`**（base_link 系，跨度 359°）：
    slam_toolbox、AMCL、手机扫描图都吃这一路
  - 单雷达回退 `start_rear_lidar:=false` 时才退回 `/scan_mapping`（老的 260° 视场）
  - **改视场必须改 launch**（`real_mapping.launch.py` 的 `rear_half_angle_rad`），
    改节点默认值无效（launch 传参覆盖）。2026-10-31 就因为 launch 写死 π/2，长期停在 180°
  - slam_toolbox **等扫描就绪再启动**（`tools/wait_ready.py` 盯扫描频率，达标后
    `OnProcessExit` 才起；2026-11-24 之前是写死的 `TimerAction 35 s`）。
    原因仍是等两路+合并稳定，否则首帧只有半圈、车不动时地图永远缺一半；
    实测 5~8 s 就稳，白等 27 s
  - `fwr-lidar-watchdog` 管**两路**（`--stale 2.5 --cooldown 15`），任一路断流就杀对应节点等 launch 重拉；
    remaps 必须用配对写法 `(('/scan','/scan_rear'),)`，扁平写法会让看门狗自己崩（2026-11-20，一天 67 次）

  - 🗺 **建图参数保护点（2026-11-28 事故：快建完时整张图突然转 ~30°，之后重影）**：
    `config/real_slam.yaml` 里 `coarse_search_angle_offset`（现 **0.52 rad = ±30°**）
    必须 ≥ 1.7 × `minimum_time_interval`（现 **0.3 s**）× 建图摇杆上限 0.60 rad/s，
    否则转弯时相邻两帧的角差贴近搜索窗口边界（事故版本 17.2° vs ±20°，余量 1.17×）→
    扫描匹配跳到隔壁错峰 → 位姿一步跳十几度、后续扫描全插错位姿。
    **不许把 `coarse_search_angle_offset` 往小改**（收到 15° 会让真值落在窗口外）。
    回环门槛也不许回退（`loop_match_minimum_response_coarse 0.45` / `fine 0.60`）：
    假回环会把整张图转走，比漏检真回环（末端留 1~3° 漂移）严重。
    `minimum_travel_heading` 保持 **0.25**（降到 0.1 会让 mapper `unable to get pointer in
    probability search` 崩溃）。回归 `tests/test_slam_params.py`；
    取证用 `tools/map_diag_jumps.py`（读 bag 找 `map→odom` 单步角差 ≥2° 的跳变）。
    ✅ **已用 bag 验证（18:13–18:43 那轮，29 分钟，commit `339af89` 冻结为基线）**：
    ≥2° 跳变 **17 次**、最大 **−5.6°**、**≥10° 的 0 次**（事故形态消失）；
    `/scan_merged` 最大间隔 104 ms；编码器 ω 与 IMU ω 分箱差中位 **0.003 rad/s**
    （右轮修好后方向正确，无打滑）；地图 `1A_end` 1028×895 @0.05 = 51.4×44.8 m，
    占据 2.6% / 空闲 66.7% / 未知 30.7%。
    现场操作约束：**转弯 0.2~0.3 rad/s、转完再直走**（直线 0.30 不影响）。

  单雷达回退时仍生效的老约束：
  - `/scan` 的后方扇区（scan 角 0° 附近 = ranges 中部）读到的是**车身**，不是障碍；
    `mask_rear_ranges` 屏蔽这一段
  - 任何拿 `/scan` 判断"是否被堵 / 能不能转向"的代码**必须忽略后方扇区**，
    否则会把自己车体当成墙（自动建图曾因此误判"三面被堵"死循环）
  - 倒装：`/scan` 角度范围 [-180°,+180°]，**index 0 侧 = 车头**，index 中部 = 车尾
- **设备路径**（2026-11-03 实测更正，原文档写反了）：
  - ESP32-S3 底盘 = **`/dev/ttyACM0`**（`ID_VENDOR=Espressif`），115200，
    `BASE_CONTROL_V2`，`S2` 为 14 字段
  - IMU DM-IMU-L1 = **`/dev/ttyACM1`**（`ID_VENDOR=DM-Tech`），921600
  - ⚠️ **ACM 编号会随插拔/重启变化**，`base_bridge` 用的是
    `DEFAULT_DEVICE`（by-id：`usb-Espressif_USB_JTAG_serial_debug_unit_...`），
    **不要写死 ACM 编号**。烧录时要用 `idf.py -p <正确的 ACM>`，
    端口被 `base_bridge` 占用时会报 `Invalid head of packet`。
- Nav2 / AMCL / EKF / Collision Monitor 已能运行；`real_navigation.launch.py use_saved_map:=true` 曾连续运行 23 小时以上。
- 已知坑：旧的 `sllidar_node` 可能残留成僵尸发布者，导致 `/scan` 有 2 个 publisher；重启导航栈前先清理。
- `base_bridge` 默认 `motion_enabled=false`、`manual_enabled=false`，不会让车动。

### 🧩 开机 = 手动模式；模式栈按需启动（2026-11-24 用户要求，已实机验证）

用户原话：「开机之后就先切到手动模式…要切换模式的时候就启动其他模式的，
**切模式时先把现有的模式清理干净**」。为此把"硬件"和"算法"分开：

| 服务 | 开机 | 内容 |
| --- | --- | --- |
| **`fwr-base`** | **enabled（常驻）** | `real_base.launch.py`：base_bridge、双雷达、IMU、EKF、scan_merger、rear_guard、静态 TF |
| `fwr-nav` | **disabled（按需）** | `real_navigation.launch.py start_base:=false`：AMCL/map_server/Nav2/collision_monitor |
| `fwr-map` | disabled（按需） | `real_mapping.launch.py start_base:=false start_slam:=true` |
| `fwr-vision` / `fwr-follow` | disabled（按需） | 人体识别 / 跟随控制 |
| `fwr-lidar-watchdog` | enabled（带 `--no-spawn`） | 只负责"发现活着但不出数据的雷达 → SIGKILL 让 fwr-base 的 respawn 重拉"；**不允许自己 `ros2 run sllidar_node`**（会和 fwr-base 抢串口、造出两个 publisher） |

### 🎚 速度/转向参数**按模式隔离**（2026-11-26 用户要求，长期有效）

改任何速度/转向参数前先核对这张表，**一个模式都不许连带改到别的模式**：

| 模式 | 线速度上限 | 转向上限 | 参数在哪 |
| --- | --- | --- | --- |
| 手动 | **0.40 m/s** | **0.74 rad/s** | 页面 `MAX_LINEAR/MAX_ANGULAR` → 云端 `JC_MAX_LINEAR/ANGULAR` → 车端 `mqtt_bridge.max_linear_mps/max_angular_rps` → 底盘 `base_bridge.manual_max_speed_mps` |
| 建图摇杆 | **0.30** | **0.60** | 页面 `MAP_MAX_LINEAR/MAP_MAX_ANGULAR`（**手动提速时不许跟着改**） |
| 跟随 | **0.38** | **0.74** | `follow_core.DEFAULTS` 的 `vmax` / `max_wheel_mps` / `steer_wmax` / `wmax` / `lidar_wmax` |
| 导航 | **0.30** | 原地 0.55；行驶中 ω ≤ **0.63**（曲率降速） | `real_nav2.yaml`（2026-11-30 10:0x 用户批准 B 方案 0.20→**0.30**，同时 auto 单轮包络 0.30→**0.40**）；倒车 ≤ **0.12** |

- 手动链是**四道闸**：页面 → 云端 `jc-api` env（drop-in `deploy/ecs/jc-api-speed.conf`）→ 车端 `mqtt_bridge` → 底盘 `manual_max_speed_mps`。
  **任何一个比其它小，摇杆推满就只到最小那个**（2026-11-26 现场：页面/桥/底盘都 0.40 了，云端还是 0.30 → 结果最快 0.3）。
- 回归：`tests/test_manual_speed_chain.py`（页面 ≤ 云端 ≤ 桥 ≤ 底盘、建图摇杆保持 0.30/0.60 且三处发送都带上限）。
- 🚗 **导航模式实际速度上限（2026-11-30 10:0x 起：`desired_linear_vel 0.30` / `max_velocity [0.30,0,0.63]` / `MAX_LINEAR_MPM 0.30` / auto 单轮包络 **0.40**）**
  - 直线 **0.30 m/s**（2026-11-30 10:0x 用户批准 B 方案，从 0.20 提回）：
    `FollowPath.desired_linear_vel = 0.30`、`velocity_smoother.max_velocity = [0.30, 0.0, 0.63]`、
    `auto_command_gate.MAX_LINEAR_MPM = 0.30`、`base_bridge.nav_max_wheel_mps = 0.40`
    ——**四处必须同步改**，前三处不同步会被平滑器截断/整帧丢弃（2026-11-02、11-29 两个旧坑），
    第四处不抬则 0.30 在每个弯上都会顶满单轮（见下面的曲率降速）。
    `max_accel 0.35` → 0→0.30 约 0.86 s；`max_decel -0.9` → 停稳 0.33 s。
  - ⛔ **0.30 是"有条件的批准"**：它只在「包络 0.40 + 曲率降速开 + ω≤0.63」同时成立时才安全。
    单独把巡航改回 0.30（包络仍 0.30）会立刻复现 2026-11-30 09:11 的「一轮 300、一轮 74」。
    历史代价（仍在）：每米雷达观测 50→33 帧、每秒扫过 0.58 个前视距离、
    窄房间 `no valid path → spin` 触发次数比 0.20 高一个数量级（见 AGENT_LOG 11-29 17:0x）。
  - 🌀 **长走廊左右摆 = 前视太短 + 固件加速滞后（2026-11-30 实测定案）**
    `use_velocity_scaled_lookahead_dist: true` 时**真正生效的是
    `clamp(v × lookahead_time, 0.40, 0.85)`，`lookahead_dist` 不生效**。
    默认 `lookahead_time 1.5` → 0.30 m/s 只有 **0.45 m** 前视，转向增益 `2v/L = 1.33 /s`；
    而固件单轮加速被 `ACCEL_MMPS2 150 mm/s²` 卡住 → `/cmd_vel_nav → /wheel/odom`
    实测滞后 **0.45 s**（互相关峰值，36% 的采样加速度钉在 150）→ 闭环变成极限环：
    右打死 0.5 rad/s 转 34°、再左打死转回来，**±17°、周期 2.5 s** 的左右摆。
    现在 `lookahead_time: 2.2`（0.30 m/s → 0.66 m，增益 0.91 /s，−31%）。
    ⚠️ 改这条**必须改 `lookahead_time`**，只改 `lookahead_dist` 完全没用（有单测钉死
    `test_lookahead_at_cruise_damps_steering_lag`：巡航前视 ≥0.60 m、1.8 ≤ lookahead_time ≤ 2.6）。
    ⚠️ 别用"降巡航"来治它：摆的幅度 ∝ 转速需求，但根因是滞后，降速只是变慢。
  - 🧭 **全局规划器 = Theta\*（2026-11-30 起，`nav2_theta_star_planner/ThetaStarPlanner`）**
    **换的只是"全局路径生成"这一个 Nav2 插件**，控制器（RPP + 旋转 shim）、曲率降速、
    代价地图、`collision_monitor`、行为树、恢复行为全部没动 →
    **房间里的转弯手感由控制器决定，和这个插件无关**。
    原因（车不动、只算路径的实测定案）：同一条**代价全 0**的直走廊（弦 10.04 m），
    横向偏差峰峰 **Smac2D 0.73 m / NavFn 0.35 / Theta\* 0.12**，
    绕行比 1.019 / 1.012 / **1.002** —— 手机上看就是「两点能直连却画成弯弧」，车跟着弧走 = 长走廊左右偏。
    已排除：AMCL（`map→odom` 中位 0°）、控制器（路径角 3.6° vs 反推 3.5°）、
    避障（弦 401 采样点代价全 0，而 Smac 的路径里还含 1 个代价 72 的格子 → 弧不是按代价选的）、
    平滑权重与 Smac 代价权重（`w_data/w_smooth/cost_travel_multiplier` 实测全部无效）。
    ⚠️ **别换回 Smac2D**（一换回去长走廊的弧和摆就复现），回归
    `test_global_planner_is_theta_star_with_sane_weights` 钉死了插件名 + 权重参数。
    ⚠️ 贴墙太近时**只调 `w_traversal_cost` 2.0 → 3.0/5.0**（只影响离墙多远，不影响直线性）；
    窄处 `no valid path` 时先看 `how_many_corners` 是否还是 8。
    ✅ **实跑已验证（2026-11-30 10:53–10:57）**：同一审计口径下，弦空闲规划偏差峰峰中位
    **0.65 → 0.08 m**、绕行 1.019 → **1.003**、可疑条数 28/35 → 8/56；
    行驶帧换向 **0.46 → 0.18 次/s**；22 个目标 0 失败、0 `no valid path`、0 `spin`。
    ⚠️ **统计"前保停车"必须 grep `Robot to stop due to front_stop polygon`**，
    **不要 grep `front_stop`** —— 后者命中的是配置期的 `[front_stop]: Creating Polygon`
    （每次 configure 一条，2026-11-30 当天 48 条），会被误当成几十次停车。
    当天真实数据：停车事件 **18** 次，全部集中在 11:50 / 11:56–11:57 两段，
    且**那两段时间内没有任何导航目标**（无 `Goal accepted/succeeded`）→ 是人/物进入停车区触发，
    与规划器无关；`front_slow` 减速 5 次；`Goal succeeded` **90**、`failed` 0。
  - 🧱 **膨胀半径 = 0.49 m（2026-11-30 11:1x 用户要求，0.48 → 0.49，已部署）**
    **全局/局部两处必须同值**（`real_nav2.yaml` 里各一份，只改一处会造成"规划器看到的墙"和
    "控制器看到的墙"不一致）。实测（车不动、只算路径）10.04/6.07/2.04 m 三组弦的偏差、绕行、
    路径点数**全部逐位相同** —— 说明 Theta* 选的路本来就在中线附近，**不骑在膨胀梯度上**；
    这个 +1 cm 的实际作用只是把墙边软代价带外扩 1 cm（不封路、不参与停车）。
    想回到 0.48：两处一起改 + 重启 `fwr-nav`。
  - 原地对准 **0.55 rad/s**（`FollowPath.rotate_to_heading_angular_vel`）。
    行驶中的 ω 由平滑器直接封顶 **0.63 rad/s**（`velocity_smoother.max_velocity[2]`，
    `min_velocity[2] = -0.63`）：这是 v=0.30 + 包络 0.40 下的可行角速度
    `(0.40−0.30)/0.1585 = 0.631`。**封在平滑器上比让 `scale_velocity_to_wheel_limit`
    事后砍 v 更好**——后者会外轮钉死、内轮爬，也就是「一轮飞转」那个形态。
  - ⚠️ **自动链第 4 道闸 `auto_command_gate.MAX_LINEAR_MPM` 必须 ≥ 导航巡航速度**
    （2026-11-29 现场：提到 0.30 后它仍卡 0.20，>0.20 的前进指令被**整帧丢弃**，
    表现「原地转一下就停」+ `controller_server: Failed to make progress`）。
    它是**丢弃式**不是限幅，写小了等于把车钉死；回归
    `test_auto_command_gate.py::test_cap_covers_nav_cruise_speed` 已钉住"闸门上限 ≥ 配置速度"。
    `MAX_BOOSTED_LINEAR (.20)` 只约束 `speed_scale>1` 的倍速，不倍速时按 `MAX_LINEAR_MPM` 放行。
  - 🧭 **「雷达和地图不重合 / 左右轮反向」先量位姿，别先怀疑速度（2026-11-29 窄房间事故）**
    - 工具：`tools/check_pose_fit.py`（车上 `python3`，只读）→ 打印"扫描点平均离最近墙距离"
      和最优刚体偏移。**<10 cm 算准，20 cm 以上基本就是位姿漂了**；事故当场 35.5 cm
      （最优偏移 `dx +0.30 dy −1.00 dyaw +12°`），重新定位后 5.8~7.2 cm。
    - **左右轮反向 = `behavior_server` 的 `spin` 恢复行为**（日志 `Running spin`），
      不是故障；它由 `planner_server: no valid path found` 触发。
    - 全局代价地图**只标近场障碍**（`global_costmap.obstacle_layer`：
      `obstacle_max_range 2.5→1.2`、`raytrace_max_range 3.0→1.5`，2026-11-29 起）。
      原因：位姿偏 12° 时距离每远 1 m 就多错 21 cm（1.2 m→25 cm、2.5 m→52 cm、3 m→63 cm），
      2.5 m 时代码会把"幽灵墙"标到远处走廊 → 规划失败 → 旋转 → 更漂。
      1.2 m 内标记保证**突然出现的人/箱子仍能被绕开**（进 1.2 m 就进全局图，1 Hz 重规划），
      且幽灵墙最多出现在车周半个车宽内（那里还有局部代价地图 + collision_monitor 兜底）。
      **别关成 `enabled: false`**（关了就没法绕行了）、**也别改回 2.5 m**（事故形态）。
      回归 `test_real_nav2_config.py::test_global_costmap_marks_obstacles_only_near_field`。
    - 恢复旋转 `max_rotational_vel 0.5 rad/s`、AMCL `max_beams 180` / `update_min_a 0.05`。
    - 多文件上传一律逐个 `scp` 并 `md5sum` 比对（曾用一条管道把第二个 yaml 写成 0 字节）。
  - 🌀 **弯道曲率降速（2026-11-30 打开，修「一轮飞转、另一轮很慢」）**
    - 根因（可算）：单轮峰值 = `v × (1 + 0.1585/r)`（0.1585 = 轨距 0.317/2）。
      巡航 0.20、auto 单轮包络 0.30 时，**全速能过的弯只有 r ≥ 0.33 m**；
      窄房间里 RPP 要 ω=0.60~0.71 rad/s（可行上限 `(0.30−0.20)/0.1585 = 0.631`），
      超出的部分被 `scale_velocity_to_wheel_limit` 按比例吃掉 →
      外轮钉死 300、内轮 74、v 一起被砍（日志 `[tx] b'v 82.9 300.0'`），
      看着就是「原地一顿一顿、一轮飞转」。0.30 时代更糟：ω 需求 ∝ v，
      撞上限的帧从 4% 涨到 10.5%。
    - 配置：`FollowPath.use_regulated_linear_velocity_scaling: true` +
      `regulated_linear_scaling_min_radius: 0.6` + `min_speed: 0.06`。
      r < 0.6 m 时 `v = v·r/0.6`（下限 0.06）：0.20 巡航时**全半径单轮峰值 ≤ 0.253**，
      0.30 巡航时 ≤ **0.379**（都留出包络余量，0.30 时代包络已是 0.40）。
      回归 `test_curvature_scaling_keeps_wheels_inside_envelope` 按 0.15~5 m 逐 1 cm 扫峰值，
      并从 `real_mapping.launch.py` 读包络、从 `firmware/.../control.h` 读 `MAX_WHEEL_MMPS`
      做交叉校验，还钉住「`max_velocity[2] ≤ (包络−巡航)/0.1585`」。
    - ⚠️ **不许关掉这个开关**（关了窄房间必然复现）；**也不许把 min_speed 调成 0**
      （2026-11-02 就是 v 被压到≈0 → 控制器每帧 abort、车不动）。
      `min_speed 0.06` 在 15 s 内能走 0.9 m，远超进度判据（0.08 m / 15 s）。
    - ✅ **0.30 已按这个条件实施（2026-11-30 09:4x 部署+验证）**：包络走
      `base_bridge.nav_max_wheel_mps`（默认 0.30，launch 设 **0.40**，固件
      `MAX_WHEEL_MMPS 400` 一致；手动通道用 `manual_max_speed_mps` 0.40，互不影响）。
      再往上提速必须同时抬包络 + 降 ω，否则 v=0.30 时连 r=5 m 的弯都要外轮 0.309 > 0.30。
    - ⚠️ **新增 ROS 参数必须重启 `fwr-base` 才生效**：老进程里没声明过，`ros2 param set`
      只会回 `Parameter not set`（2026-11-30 现场踩到）。只改 yaml/launch 也要重启对应服务，
      python 虽是符号链接安装但**参数声明在进程启动时**。
  - 倒车 **≤ 0.12 m/s**（`max_reverse_mps`，且车尾守卫必须无近障）。
  - `wheel_speed_scale = 1.0`（没有额外缩放）；夹在底盘之前还有 `collision_monitor`
    的停车多边形（只停不减速）。

### 🔗 控制链路：WiFi / 4G / 蓝牙（2026-11-29 用户要求）

手动模式状态行第 5 格「控制链路」（在「手动授权」右边，`#linkCard`，状态行改 `repeat(5,1fr)`），
点开 `#linkPicker` 选三路之一。**三路的语义不一样，改之前先看这张表**：

| 选项 | 语义 | 车端动作 |
| --- | --- | --- |
| **WiFi** | 云控制（默认）。**只做偏好 + 实况显示** | 不绑网卡、不改路由 |
| **4G** | 同上（用户明确要求：切链路不能让车失联） | 同上；`link_actual` 由内核默认路由判断 |
| **蓝牙** | 近场直连车端 BLE GATT，**控制报文走蓝牙**，状态/地图/视频仍走云 | 新增 `fwr-ble.service`（`ble_ctrl_bridge`） |

- **`link_actual` 的判据是内核默认路由**：`ppp* → 4g`、`wl*/eth* → wifi`，
  **`enx*`（EC200A 的 RNDIS）必须排除**（不通外网，算进来会把实际链路错报成 WiFi）。
  纯函数 `link_utils.default_link_from_route_table()`，有单测。
- 状态里新增短字段 `link_pref` / `link_actual`（≈40 B/帧，10 Hz ≈34 MB/天），
  蓝牙服务上线后还有 `ble.{ready,clients}`。
- ⚠️ **云端 `cloud/api/app.py` 的 nav 白名单必须同步加 `link`**（和 11-24 的 `mode` 同一个坑：
  漏了车端就永远收不到，页面点了没反应）。
- 🔵 **蓝牙通道 = Web Bluetooth 直连，不是"车端蓝牙转云"**
  - 页面 `bleConnect()` 用 `navigator.bluetooth.requestDevice({namePrefix:'fwr-'})`，
    UUID 车端/页面**必须逐字符一致**（`tests/test_ctrl_link.py::test_ble_uuids_match_car_side` 钉死）：
    `SERVICE 6f776572-626c-6500-…`、`RX 6f776572-626c-6501-…`（手机写）、`TX …6502…`（notify）。
  - ⚠️ **Web Bluetooth 是 [SecureContext] API：只在 HTTPS（或 localhost）页面存在**。
    我们的页面走 `http://8.163.69.109/car/` → Android 上 `navigator.bluetooth` **是 undefined**，
    2026-11-29 现场就是被误判成"平板不支持蓝牙"。真实可走的路只有两条：
    ① Android Chrome 把本页加白名单（`chrome://flags/#unsafely-treat-insecure-origin-as-secure`
    填页面 origin → Relaunch）；② 用 HTTPS 打开：**2026-11-29 已在云端加了 443 的
    `default_server` 块**（`/etc/nginx/sites-available/jc-car-https-default`，复用
    `jccontrol.xyz` 的 Let's Encrypt 证书）→ `https://8.163.69.109/car/` 可用，
    证书主体是域名、用 IP 访问会告警，点「继续前往」后 `isSecureContext` 为真。
    实测：外网 `https://8.163.69.109/car/` → **200 / 233370 B**（与本地 md5 一致）、
    `wss://8.163.69.109/ws/control/...` 握手 **101**、`/api/` 走同源 401（需登录，链路通）。
    ⚠️ **域名 `jccontrol.xyz` 在大陆不可用**（443/8443 都被 RST），所以只能靠 IP + 告警绕过。
    ⚠️ HTTPS 页面上相机 LAN 直连（`http://<lan_ip>:8081`）会被判混合内容 → 自动落到同源中继。
    页面必须按 `isSecureContext` / `navigator.bluetooth` / iOS 三种原因分别提示
    （`BLE_WHY` + `BLE_HELP`），别再说"此手机不支持蓝牙"。
  - ⚠️ **iOS Safari 没有 Web Bluetooth** → 蓝牙选项置灰并提示；只有 Android Chrome 能用。
  - ⚠️ **浏览器必须是 Chrome 本体**：夸克/UC/微信/WebView 的 UA 里也带 `Chrome/NNN`，
    2026-11-29 就是被夸克的 `Chrome/144` 骗成"支持"，实际 `requestDevice` 立刻失败。
    页面现在用 `BLE_VENDORS` 厂商表 + `bleBrowserName()` 显示真实外壳名，
    不达标时给「用 Chrome 打开本页」（`intent://…#Intent;scheme=https;package=com.android.chrome;end`）。
    `NotFoundError` **不许再静默**（以前直接 return，用户看到的就是"点了没反应"）。
  - ⚠️ **BLE 链路会自己断（实测只撑 32 s，2026-11-29 15:00:15→15:00:48）**：
    车端 `journalctl -u fwr-ble` 有 `蓝牙客户端开始订阅（共 1）` → 32 s 后 `蓝牙客户端断开（剩 0）`，
    同时内核报 `Bluetooth: hci0: Opcode 0x2039 failed: -38`（0x2039 = LE Set Ext Adv Enable，
    是 BlueZ 收尾时的无害报错）。页面现在**自动重连**：`bleGattUp()` 共用句柄获取，
    `bleScheduleReconnect()` 600 ms 起、最多 6 次（≈15 s），卡片显示 `蓝牙⟳`，
    重连期间控制继续走云（不会失控：BLE 指令 ttl 800 ms + 车端 `_slew` 会停）。
    主动断开/切走链路 `bleReset()` 必须 `clearTimeout(bleRetryTimer)`。
  - 蓝牙必须由**用户手势**发起（点选项），刷新后**不恢复**蓝牙选择（回落 WiFi），
    否则会出现"界面说蓝牙、其实没连"的假状态。
  - 车端 `ble_ctrl_bridge` 只做搬运：写入的 JSON 丢到 `/ble/in`，
    `mqtt_bridge._on_ble_in` 用**和 MQTT 完全相同**的 `parse_command` 钳位 + ttl +
    `motion_enabled`/`manual_enabled` 双门控，**没有任何绕过安全链的新路径**。
  - ⚠️ `fwr-ble.service` 必须 **`User=root`**（BlueZ `GattManager1` 只有 root 过 polkit），
    且 `PartOf=fwr-base.service`（底盘栈没了就没有可控对象）。
  - 依赖用 Ubuntu 自带 `python3-dbus` / `python3-gi`，**不要 pip 装 `bless`**（venv 里没有 gi 绑定）。
- 参数：`ble_ctrl_bridge` 只有 `adapter`（默认 `hci0`）和 `name`（广播名 `fwr-n305-ctl`）。
- ⚠️ **节点属性不能叫 `clients` / `ready` 这类 rclpy 自带名字**：`Node.clients` 是只读属性
  （服务客户端列表），赋值直接 `AttributeError: can't set attribute 'clients'`
  （2026-11-29 首次上车就崩，systemd 狂重启）。BLE 节点里用的是 `ble_clients` / `ble_ready`。
- 回归：`tests/test_ctrl_link.py`（37 例：路由解析/RNDIS 排除/链路归一/BLE 报文/UUID 一致/
  按钮位置/云端白名单/unit 权限）。

- 🛑 **停止要"软停"（2026-11-26 用户要求，已实机部署）**：固件 `base_command()` 里
  `if (left==0 && right==0) base_stop(c);` → 零指令**直接归零 PWM**，所以原来停是"撞停"。
  现在两层配合：
  1. ROS `BaseBridgeCore._slew()`：指令过期/归零时按 `base_bridge.manual_decel_mps2`
     （默认 **0.50 m/s²**，0 = 关）逐帧减速，降到 0 才发 `x`；换向必须先过零；
     **导航（`_command_source=='auto'`）`decel_enabled=False`，保持说停就停**；
     故障/急停/门控/传感器未就绪走 `halt()` → 立即 `x`，不减速。
  2. 固件 `ACCEL_MMPS2 150` / `DECEL_MMPS2 600`（原来单一 150）：减速更陡，
     让 ROS 的斜坡成为限速方；否则 0.4→0 要 2.7 s、滑行 0.54 m。
  实测 0.40 m/s → **0.8 s 停稳、滑行约 0.16 m**。回归 `tests/test_base_decel.py`（10 例）。
  `x` 永远是最快的硬停（急停/死手链路就是它）。

- 硬件节点在 `real_mapping.launch.py` 里用 `start_base` 门控（`_both()` 组合其它开关），
  **只有一处节点定义**，`real_base.launch.py` 只是 `start_slam:=false` 的薄包装。
- 导航栈的 `scripts/run_navigation.sh` 在 `FWR_START_BASE=false`（`fwr-nav.service` 里设）
  时**跳过整套"清理旧栈"**：否则它会 pkill 掉 fwr-base 的 `base_bridge`，
  再因为"进程又回来了"误判旧栈仍在 → `exit 1` → 重启循环（2026-11-24 10:48 踩过）。
- ⚠️ **云端 `cloud/api/app.py` 的 `/ws/control` 是「字段白名单」**：`nav` 类消息只转发
  `action` / `name` / `map`（2026-11-24 补了 `mode`）。**新增任何 nav 字段都必须同步加到这里**，
  否则手机发了、车端收不到——现场表现是「点导航模式，等 1 min+ 一直等待导航栈就绪」，
  车端日志却只有 `已切到手动模式`。诊断方法：在车端订阅 `robot/<id>/nav` 看报文。
- ⚠️ **车端未知模式一律忽略、不许回落成手动**：`_switch_mode` 收到空/非法 mode 只打
  `忽略未知模式`，保持现状（旧写法回落 manual，等于把"切导航"执行成"停车"）。
- 切模式由 `mqtt_bridge` 的 **`mode` 动作**（手机发 `{type:'nav',action:'mode',mode:...}`）：
  1. 确认 `fwr-base` active（不在就拉起来）；
  2. **停掉所有不属于目标模式的栈**，每个都等 systemd 真报 `inactive/failed`；
  3. 再启动目标栈；4. 状态上报 `mode` = `manual|nav|map|follow`（`_sync_mapping_mode` 每 5 s 按真实服务状态对账）。
- ⚠️ 新增 launch 文件后必须 `colcon build --packages-select fwr_bringup --symlink-install`，
  否则 `ros2 launch` 报 `file 'xxx.launch.py' was not found in the share directory`。
- 🛠 **构建只走 `scripts/build.sh`（2026-11-29 定规矩，两个坑都是违反它来的）**
  - 脚本固定 `cd ros2_ws` + `colcon build --symlink-install`，用法：
    `scripts/build.sh --packages-select fwr_bringup`。
  - ⚠️ **不许在仓库根跑 colcon**：colcon 按 cwd 另建一套平行的 `build/ install/ log/`，
    那套没有依赖包的 `package.sh` → `Failed to find .../share/<pkg>/package.sh` 直接失败
    （2026-11-29 15:11 踩过，误建的那套已挪到车上 `/tmp/colcon-root-junk-*`）。
    全部服务/脚本只认 `ros2_ws/install`，仓库根那套没人用。
  - ⚠️ **不许不带 `--symlink-install`**：会把 `install/fwr_bringup/share/.../launch`
    变成**真实拷贝**，launch 里靠 `__file__` 反推仓库根就算错 →
    `_tf_gate()` 路径为空 → `python3 ''` 秒崩（日志只有 `can't find '__main__' module`）→
    `collision_monitor` 永远 unconfigured → 手机一直「等待安全链（碰撞监控）」。
    2026-11-29 14:41 蓝牙部署时正是这么踩的。
  - `_repo_root()` 已改成**向上搜索**（源码布局/拷贝安装都能活，
    回归 `tests/test_launch_repo_root.py`），但**仍推荐 symlink-install**：
    否则改 launch/config/python 还得手工拷到 install（拷贝安装下 `ros2 run` 读的是 install 副本）。
  - ✅ **2026-11-29 16:00 已把 `fwr_bringup` 切成符号链接安装**（其余包仍是拷贝，互不影响）：
    `install/fwr_bringup/share/fwr_bringup/launch/*` 直接指向 `src/...`；
    python 模块经 `fwr-bringup.egg-link` → `build/fwr_bringup/fwr_bringup`
    （该目录本身是 `src/fwr_bringup/fwr_bringup` 的软链）→ **改 src 立即生效，不必再手工拷 install**。
    ⚠️ 只有 `setup.py` 的 `entry_points` / `data_files` 变更才需要再跑一次 `scripts/build.sh`
    （新增 `.py` 文件、改 launch/config 都不用）。
    ⚠️ 备份在车上 `/tmp/fwr_bringup_bak_<ts>/{install_fwr_bringup,build_fwr_bringup}`（16 MB），
    出问题 `cp -a` 回去即可。
    ⚠️ 构建脚本自身踩过 `set -u`：`/opt/ros/humble/setup.bash` 有未定义变量
    （`AMENT_TRACE_SETUP_FILES`），开 nounset 会在 source 那行直接退出、看起来像"构建失败"。
    脚本现在 `set -eo pipefail` + source 前后 `set +u`/`set -u`，别再改回去。
- ⚠️ systemd 单元必须带 `Environment=HOME=/home/manbaout`（+ `ROS_LOG_DIR`/`FASTRTPS_...`），
  缺 HOME 会让节点报 `failed to configure logging: Failed to get logging directory` 后 abort
  （2026-11-24 fwr-base 起来就崩，就是这个）。
- 实机验证（2026-11-24）：`mode=map` → nav 停/map 起、**base_bridge 始终 1 个**、
  `/scan_merged` 10 Hz；`mode=nav` → map 停、amcl active、安全链输出 20 Hz；
  `mode=manual` → 导航/建图全停、只剩硬件层、扫描 10 Hz。
- 🗺 **"保存地图"不许抢占当前导航地图；重新定位只认 `map_server` 加载的那张**（2026-11-24 现场定版）
  - `mqtt_bridge._on_map_edit`（手机地图编辑器/建图保存走的都是它）：
    **建图模式（`_mapping_mode` 或 `mode=map`）只写 `maps/phone/<name>.{pgm,yaml}`，
    不改 `~/.config/fwr/last_navigation_map`**；导航模式里的编辑仍更新指针（那是显式改当前图）。
  - 症状回顾：保存动作改写了状态文件 → 切回导航时 `map_server` 起的是**新图**，
    而手机图面还是上一张（地图图片只在 `set_map` 时上传）→ 看起来像"重新定位匹配错了地图"。
  - 因此 `_switch_mode(target='nav')` 结束时会 `_init_active_map()` +
    `_publish_map_file(_active_map_path)`，保证**手机图面 = `/map`**；`set_map` 那条路
    原本就有 `_publish_map()` 兜着，别再重复加。
  - `auto_initial_pose` 的地图来源就是 `/map`（没有第二条路），所以**要换导航图必须换掉
    `last_navigation_map` 并重启 `fwr-nav`**；换图时日志会打
    `地图 WxH @res m（换图，掩码已清）`，重新定位成功日志带同样的地图指纹。
  - ⚠️ `auto_initial_pose._on_map` **无条件清 `_mask_cache`**：换**同尺寸**的另一张图
    时如果不先清空，会拿旧地图的墙面掩码去匹配新图（旧写法只在尺寸变化时清）。
  - 回归：`tests/test_map_save_scope.py`（4 例）。现场核对用
    `grep -o "yaml_filename[^,]*" /tmp/launch_params_*` 看 `map_server` 到底加载了谁。
- 📷 **导航模式也有摄像头（2026-11-24 用户要求）**：`#navCamBtn`（右侧竖排按键第一颗，
  排在「重新定位 📍」上面；整列 `#zoomCtl` `bottom` 86→**62 px**）→
  `#navCamPane`（盖在地图上的悬浮层，`z-index 40`，地图编辑器 60 在它上面）。
  复用同一路 MJPEG `/video`，但**独立一个 `<img>`**（手动模式那块在布局流里，不能共用）。
  切出导航模式会在 `applyMode()` 里自动关掉；断流自愈 / 切后台断流与手动模式同款。
  画面本体挂在 `#navTopWrap` 里（绿色状态行下面），**不用写死的 top**。
- 🗺 **顶部两行是透明浮层，直接压在地图 / 摄像头画面上**（2026-11-24 用户最终定版）：
  `#navView` 仍是**竖排 flex**，但 `#navTopWrap` 是
  **`position:absolute; left/right:0; top:0; background:transparent; pointer-events:none`**
  ——**没有框、没有底色**，只浮两行字（白字行 + 绿字行）。
  `#mapCanvas` `order:2; flex:1 1 auto; min-height:0` 因此**铺满整个 #navView、从最顶上开始画**；
  打开摄像头时 `#navCamPane`（`order:0`）先占位，画布自动排在它下面吃掉剩余高度。
  ⚠️ **文字压在白色地图上必须靠描边**：两条子行都有
  `-webkit-text-stroke:1.1px rgba(0,0,0,.78)` + `paint-order:stroke fill` + 一层浅 text-shadow
  （2.2px 太粗，用户 2026-11-24 让改细；再调就动这一个数字）。
  Safari/WebKit 的 `paint-order` 让描边画在字心下面，字不会变细；改动这两条文字样式时别把描边删了，
  否则白底上白字直接看不见。
  ⚠️ **`pointer-events:none` 不能删**：否则浮层会吃掉地图的捏合/拖动/点击。
  ⚠️ 历史：11-24 早些时候用户要求"地图画布从提示条下面开始画"、提示条带一块扁平深色底；
  **之后又被用户改成"像摄像头画面那样完全透明"**。以本条为准，不要照旧记录改回去。
  也不要再改回"绝对定位浮层 + JS 量高度补偿"（`--navTopH` / `layoutNavTop` 已废弃）：
  量高度永远有窗口期（隐藏时量到 0、画面打开时挤没地图）。
  两条子行都是 **`white-space:nowrap` + `text-overflow:ellipsis`，强制各占一行**（用户明确要求，
  不许换行——换行会把整块顶高、地图跟着跳）。绿字行**不显示位置坐标**（`updateNavStatus()`
  只拼 `状态 · 地图 · 授权`，坐标看地图车标即可）。
  摄像头画面 `#navCamPane` 同样**直角、无边框无阴影**、宽度顶到两边。
  ⚠️ **画面上没有 ✕ 关闭按钮了**（2026-11-24 用户要求删掉）：开关都靠右侧那颗 📷
  `#navCamBtn`——点一下开、再点一下关（`onclick` 里按 `navCamWanted` 分流）。
  📷 **打开画面时画面移到最上面、两行提示浮在画面上**（用户要求）：`#navCamPane{order:0}`
  排在提示条(1)/画布(2) 前面，同时给 `#navView` 加 `.cam-open`，
  ⚠️ **`#navCamPane` 必须是 `#navView` 的直接子元素**（原来的写法塞在 `#navTopWrap` 里，
  那样 `order` 只在提示条内部生效，画面永远排在文字**下面**——2026-11-24 现场截图就是
  「文字一条带、视频在它下面」）。
  让 `#navTopWrap` 变 `position:absolute; top:0` 盖在画面上。关掉画面要摘掉 `.cam-open`。
  ⚠️ 这个状态下提示条**背景必须完全透明**（用户明确要求：只显示文字，背景就是视频），
  靠 `text-shadow`（4 段深色阴影）模拟描边保证在明亮/杂乱画面上还看得清；
  **不要**给它加半透明底色。
  提示条是 `pointer-events:none`，所以浮在上面也不会挡住画面的 ✕ 关闭按钮。
  画布尺寸变化由 `ensureNavCanvas()`（尺寸真变了才 `resizeCanvas()`）在
  切模式 / resize / 每 1.5 s 兜底一次。
- 🧭 **建图模式：右侧竖排按键挪到左边、摇杆靠右（2026-11-25 用户要求）**
  - 原因：原来右手同时要够「居中偏下的摇杆」和「右侧竖排 📷 🧭 ＋ －」，
    建图时一手挡一手。现在**建图模式**下按钮列到左边、摇杆贴右边：右手握摇杆、左手点按钮。
  - 实现：`applyMode()` 里 `document.body.classList.toggle('map-mode', isMap)`，
    CSS 只有两条：`body.map-mode #zoomCtl { left:10px; right:auto }`、
    `body.map-mode #mapJoyWrap { justify-content:flex-end; padding-right:12px }`。
  - ⚠️ **只作用于建图模式**：导航模式 `#zoomCtl` 仍在右侧（用户没要求动它，有单测钉死）。
    改这几个位置别顺手把导航一起挪了。
  - 建图模式实际显示的是 📷 / 🧭 / ＋ / －（📍 在建图里是 hidden，`#relocBtn` 被 `isMap` 关掉）。
  - 回归：`tests/test_map_mode_layout.py`（4 例）+ 内联 script `node --check` 通过。
- 🗑 **左下角「1 m」比例尺图例已删**（2026-11-24 用户要求）；要恢复就在
  `render()` 里重新加回绘制段（原实现：`nice` 取 0.5/1/2/5/10/20 里 ≤130 px 的最大值）。
- 实机 RViz 的“两点导航”面板：**单击一次**表示从当前位置前往点击点（`/explore/start_fixed_goal`）；**连续点击两次**表示先到起点再到终点（`/explore/start_two_point_goal`）。现场人员点击“开始导航”时面板自行开启 `motion_enabled`、等待 `/base/ready`、申请 `/base/arm_auto`，然后发送目标；点击“停止导航”或任务结束/失败时请求停机并关闭运动门。无需另开终端运行授权脚本。该按钮流程已构建和通过单元测试，**尚未由现场人员验证完整实车按钮操作**；最新证据见 `docs/AGENT_LOG.md` 末尾。代理不得代替用户点击按钮或打开运动门，除非本次会话另有明确授权。


### 当前已验证参数快照（2026-10-30，换橡胶轮后）

**底盘/固件**（`firmware/esp32s3_base_control/main/control.c`）
- `MAX_DUTY 0.90`、`BASE_DUTY 0.60`、`DUTY_RAMP_PER_S 0.5`
- 失速：`STALL_SPEED_MMPS 4`、门槛 12% 指令、`STALL_LIMIT_S 2.0`
- 超速：`OVERSPEED_MMPS 700`、窗口 0.4 s

**里程计**（`base_bridge_core.py`）
- ⚠️ **`track_m 0.317`**（2026-11-11 换 WSDC2412D-V3 + 100 mm 轮 + 卷尺实测 317 mm；
  旧值 0.262 / 0.268 作废）、`circumference_m 0.314159`、`counts_per_rev 6400`
- 任何"单轮包络"计算（`follow_core.limit_pair`、`base_bridge.manual_velocity`）
  **必须用 0.317**，用旧值会把上限算小 1.3 cm/s → 底盘整帧丢弃 → "跟随中但车不动"
  （2026-11-21 实机 11 次 `Rejected out-of-range manual velocity`）。有单测钉死。
- 3 米实测误差 +0.20%（换胎后标定）

**IMU 航向修正**（`fwr_imu/node.py` + launch `imu_yaw_scale`）
- `yaw_scale 1.019`（雷达互相关实测：转一圈真值 362.58°，陀螺积分 355.84°）
- **EKF 吃的是 `/imu/data_raw` 的 vyaw**，姿态四元数不进 EKF；
  换 IMU/改安装后必须重标此系数

**AMCL**（`real_localization.yaml`）
- `max_beams 120`、`laser_max_range 8.0`、`min/max_particles 1000/5000`
- `recovery_alpha_slow/fast = 0/0`（**关闭随机粒子注入**，否则车不动位姿乱跳）
- `update_min_d/a 0.10`

**Nav2**（`real_nav2.yaml`）
- 巡航 `desired_linear_vel 0.15`、前视 `lookahead_dist 0.55`（0.35~0.75）
- 旋转 shim `angular_dist_threshold 1.2 rad`（<0.6 会“转过头”）
- `use_collision_detection: false`（RPP 预测误报太多，由 collision_monitor 兜底）
- 膨胀 `inflation_radius 0.30`、`cost_scaling_factor 2.0`
- Smac `cost_travel_multiplier 8.0`（本版本**没有** `cost_penalty` 参数）
- `front_stop` 半宽 0.24 m、3 点触发、`simulate_ahead_time 0.5`

**已知 Nav2 坑（务必知道）**
- `collision_monitor` 触发一次 `stop` 后会**卡死不再处理指令** →
  `/cmd_vel_auto_safe` 恒为 0、车不动。用 `tools/chain_watchdog.py` 自动重启，
  或手工 `ros2 lifecycle set /collision_monitor_forward deactivate/activate`。
- 🩺 **冷启动"导航栈正在启动"永久卡住 → 已加错峰 + 12 s 就绪补齐（2026-11-25）**
  - 现场：开机 08:37，40+ 节点同时向 DDS 注册，`/amcl/change_state` 应答超时 →
    `lifecycle_manager` **超时一次就放弃且不重试** → `map_server`/`amcl` 永远 `inactive`、
    Nav2 几个停在 `unconfigured`，手机端「导航栈正在启动」永远不消失。
  - 实测**正常启动只要 6 s**（11-24 11:10:21 起，11:10:26 `collision_monitor` 已 active），
    所以"90 s 宽限"没意义。
  - **修法一（错峰）**：`real_navigation.launch.py` 的 `_late(5.0, Node(...))` 把
    `trail_reverser` / `frontier_explorer` / `map_autosave` / `pose_checkpoint` /
    `room_labels` 延后 5 s；**安全链、`auto_activate_nav`、`auto_initial_pose`、安全选择器
    必须立即起**（有单测钉死，别把它们也套进 `_late`）。
  - **修法二（补齐）**：`tools/chain_watchdog.py` 的 `READY_NODES`
    （`map_server/amcl/controller_server/planner_server/behavior_server`）：
    首次启动 **12 s** 仍非 active 就补 `configure/activate`，运行中掉线 **8 s** 就补，
    冷却 20 s、最多 4 次（`ready_due()` 纯函数 + 单测）。
  - ⚠️ **2026-11-29：`READY_NODES` 补上 `velocity_smoother` / `bt_navigator`**
    （实测漏了这两个：前者卡 `unconfigured` → `/cmd_vel_nav` 过不去、**车不动**；
    后者卡 `unconfigured` → **收不了导航目标**。补完后现场日志可见
    `补 configure：成功`，7 个节点全 `active`）。
  - ⚠️ **雷达看门狗另有一条判据：`/scan` 的发布者从 ROS 图里消失（2026-11-29）**
    - 现象：前雷达进程活着、老订阅者（base_bridge/滤波/看门狗）照旧 10.7 Hz，
      但新起进程（如重启后的 `frontier_explorer`）完全看不见发布者
      （`Publisher count: 0`、`node list` 里没有该节点）→ 手机报
      `导航被拒绝：preflight failed: scan`，而"收不到帧"判据一句日志都没有。
    - 现在 `_check` 里用 `count_publishers()`：**0 个发布者持续 5 s、且不在冷却期 → 重启该节点**
      （`publisher_missing_due()` 纯函数 + 单测）。修这种卡死只需
      `sudo kill -9 <前雷达 pid>`，launch 会自动重拉；SIGKILL 后短暂
      `Publisher count: 2` 是旧 participant 没过期，等 20~30 s 自行收敛，**别当重复 publisher 再杀**。
  - ⚠️ **只许有一个 `fwr-lidar-watchdog`：系统级（root）那个**。2026-11-29 发现
    `~/.config/systemd/user/fwr-lidar-watchdog.service` 也在 enabled 跑旧代码（无参数、spawn 开着），
    而它以 `manbaout` 身份**杀不动 root 雷达**（日志 `kill: ... 不允许的操作`），只会重复清代价地图。
    已 `disable --now` 并移到 `~/fwr_unit_backup/`。
  - ⚠️ **`READY_NODES` 绝不能并进 `MONITORS`**：后者走 `_fix()` 会**杀进程**，
    而且 `MONITORS` 是"安全链"语义；就绪补齐只改生命周期状态、不杀进程、不发速度。
  - 实测（11-25 08:47 重启后）：6 个节点全 `active`、安全链 20.6 Hz、
    播种 `match 0.039 m (0.86,-2.96,-105°) 贴墙 88%`、30 s 内 0 次误触发。
  - ✅ **自愈已实机验证（11-25 08:52）**：`kill -STOP` 冻结 `lifecycle_manager_navigation`
    后人为 `deactivate planner_server` → 看门狗在 **+18 s** 打
    `导航栈 planner_server 卡在 inactive（第 1/4 次）→ 补激活`、
    `补 activate：成功` → **+21 s `active [3]`**；40 s 内 0 次重复补激活（不和 manager 打架）。
  - ⚠️ **Nav2 的 `lifecycle_manager` 在"bond 丢失"时会自己整栈重建**（实测直接
    `deactivate planner_server` → 3 s 内 resume 全栈、7 s 回到 active）。
    所以**只有"初始 bringup 时 change_state 超时 → 管理器放弃退出"这一种**才需要看门狗；
    测试它必须先把 manager `SIGSTOP` 掉，否则测的是 manager 自己。
  - ⏱ 18 s 的构成：`ready_drop_grace_s 8 s` + `_health` 5 s 定时器 + 状态异步查询延迟。
    嫌慢可把 `_health` 的轮询周期从 5 s 降到 2 s（约 −3 s），一般不必。
- ⚠️ **监控"一直是 inactive"也要管（2026-11-22）**：雷达在启动期反复超时重启时，
  `collision_monitor` 首次 activate 会因 TF 未就绪失败 → `lifecycle_manager` 放弃 →
  节点**永远停在 inactive**，`/cmd_vel_auto_forward_filtered` 恒无 → 手机端
  `chain=false`，一直显示「等待安全链（碰撞监控）就绪…」（实测 40 分钟没人恢复）。
  旧看门狗只判"输入 20 Hz + 输出静默"，且被"不是 active 时没输出正常"早退放过。
  现在 `chain_watchdog._watch_inactive()`：非 active 持续 > `inactive_grace_s 90 s`
  就补 `configure/activate`（30 s 冷却、最多 3 次、**只补激活不动车**）；
  launch 里看门狗加了 `respawn=True` + `PYTHONUNBUFFERED=1`（它的日志以前被
  4 KB 缓冲吞掉，journald 一行都看不到）。改完**要重启 `fwr-nav` 才生效**。
- 底盘 `motion_enabled=false` 时所有速度指令被丢弃；
  面板“开始导航”会自己开门，但**手动测试时必须先设 true**。

### 工具环境（2026-10-24）

- 用户级 skill：`~/.agents/skills/ros2-engineering-skills`（Apache-2.0，DSH 已识别）。
- ROS MCP：`~/.local/share/fwr-ros-mcp/venv`（`ros-mcp 3.1.2`）+ 只读包装 `~/.local/bin/ros-mcp-readonly`；DSH 的 `mcp-ros` 行已启用，HMR 热加载 11 个只读工具。
- `rosbridge 2.0.8` 监听 9090；连接地址 `127.0.0.1:9090`，端到端只读验证通过（35 节点、`/scan` 720 点）。
- 机器人上 `fwr-media.service`（2026-11-21 起）监听 **8081**，把相机画面转 MJPEG 给手机
  服务端跑 `tools/robot_mjpeg_server.py --fps 0 --quality 70 --width 480 --fallback-test-pattern`
  （`--width 480` = 送到手机的是 **480x360 / 16.8 KB / 2.1 Mbps**；去掉它则按原图
  640x480 / 44 KB / 5.3 Mbps 送。`--width` 是**唯一**需要服务端二次编码的路径，实测 encode 6 ms）：
  **`--fps 0` 千万别改成 10**——节点 15 fps 与限速拍频后实际只出 7.5 fps，延迟翻倍。
  `--fallback-test-pattern` 会在相机没起时先出测试图案。延迟数据见
  `docs/hardware/vision.md`（DDS 2.8 ms、服务端帧龄 24~54 ms、手机 15 fps/67 ms）。
  相机由 **`fwr-camera.service`**（`ros2 run fwr_bringup hp60c_uvc_node`）独占 `/dev/video0`，
  发布 `/robot/camera/{color,depth}/image_raw` + `color/image_raw/compressed`（原 JPEG）；
  MJPEG 服务只订阅 ROS 话题，优先走 compressed。
  ⚠️ **HP60C 走 UVC 裸流**：厂商 `ascamera_node` 在本机 **1 s 后自己停流**（闭源 SDK），
  且**不要 `kill -9` 它**（会弄没 `/dev/video0`，用 `3-1.3/authorized` 0→1 复位）；
  竖屏格式 = 2560 B 头 + JPEG 640×480 + 深度 640×480×2（**0.1 mm**）+ 512 B，≈630 KB/帧。
  hub 上 640×642 只有 **9.3 fps**，1280×720 只有 0.9 fps。详见 `docs/hardware/vision.md` §3.6.2。
  ⚠️ **HP60C 裸流是左右镜像的**（2026-11-21 用户用手机相机对照确认）：绕开厂商 SDK 直接读
  UVC 拿到的是镜像画面（厂商 SDK 里应该是翻过的）。`hp60c_uvc_node` 的参数 **`mirror`
  默认 `true`**，会把**彩色 JPEG（重编码）与深度图一起翻正**，两者保持对齐；
  代价是相机节点 CPU 从 ~9% 涨到 **~21%**、单帧 34 KB → **44 KB**（q92）。
  换相机/换固件后要重新确认这一项（对着带文字的东西看字是否正常，或把手放镜头左侧看画面左右）。
- 📷 **第二路相机：120° 广角 5MP（2026-11-25 接入）**
  - 硬件：**Xitech 5MP USB Camera**（`0abd:8050`）→ `/dev/video2/3`，
    稳定路径 `/dev/v4l/by-id/usb-Xitech_5MP_USB_Camera_20250923107-video-index0`；
    MJPG 最高 2592×1944@30，**实际只能出 19.4 fps**（150 帧/7.75 s，换 720p/480p/240p 都一样，
    `--set-parm=30` 报成功但没用）。⚠️ 别用 YUYV。采集用 **640x480**（4:3 全视场、解码更便宜，
    输出 480x360 与主摄同比例）。
  - 车端：`tools/robot_mjpeg_server.py` 的 `WideUvcThread` 用 `v4l2-ctl` 拉裸流、
    按 `FFD8..FFD9` 切帧（`split_jpeg_frames`，70 帧 0 坏帧）、**零转码透传**；
    `GET /video?cam=wide` 取广角（`deploy/systemd/fwr-media.service` 里
    `--wide-size 640x480 --wide-width 480 --wide-fps 20 --wide-quality 60 --wide-fps-4g 12`），
    `/video` 仍是 HP60C；`/healthz` 带 `wide` 字段。设备按 by-id 自动找、拔掉每 3 s 重试。
  - ⚠️ **切画面必须换新的 `<img>` 节点**（`camMount()` + `replaceWith`）：WebKit 不认
    `removeAttribute('src')` 断流，旧 MJPEG 长连接不断，切几次就攒满同域 6 条连接 →
    **两路全黑**（2026-11-25 现场）。手动/导航/跟随三块都是这套。
    ⚠️ 只换节点**还不够**（iOS 僵尸 TCP 不会立刻关，服务端还在写得进去，6 s 超时都触发不了）：
    服务端另有 **`MAX_STREAM_CLIENTS = 2` + 踢最旧连接**，保证新连接永远进得来；
    页面重连有 **3 s 限速**（`camMountedAt`），别让兜底巡检刷成连接风暴。
  - ⚡ **切换后另一路停流**：`--wide-idle-pause 15` —— 广角没人看满 15 s 就 kill 掉
    `v4l2-ctl` 释放相机（再点 ~1 s 冷启动）。主摄那路是 ROS `compressed` 透传、零转码，
    停它得停整个 `fwr-camera`，所以只停广角。
  - 右上角切换键显示**当前**摄像头名（`主摄 ⇄` / `广角 ⇄`），不是"点了会切到哪颗"。
  - 手机页：手动模式画面**右上角** `#camSwap`，**只在画面打开时出现**；
    断流自愈/兜底重连都带当前选择。导航模式那块共用同一选择（`#navCamSwap`）。
  - ⚡ **帧率三个坑（2026-11-25 优化，10 → 20 fps）**：① `v4l2-ctl` 不设 `--set-parm`
    时相机**只出 10 fps**（设 30 后 `cap_fps` 实测 30.1）；② 用"距上次发送 < 1/fps 秒就丢"
    会和 30 fps 源**混叠**（目标 20 实际只有 15），必须用 `decimate_step()` 累加器抽帧，
    且广角 hub 要 `fps=0` 别再二次限速；③ 720p 全尺寸解码 3.60 ms/帧，
    目标宽 ≤ 源宽一半时用 `IMREAD_REDUCED_COLOR_2` 降到 1.43 ms。
    实测：**20.1 fps / 22.9 KB/帧 / 3.76 Mbps**，观看时 CPU 36.6%、空闲 17%。
    ⚠️ **4G 自动降帧**：每 5 s 读 `/proc/net/route` 挑默认路由（跳过 `enx*` 的 RNDIS），
    落到 `ppp0` 就自动降到 `--wide-fps-4g 12`（≈2.2 Mbps），回 WiFi 自动回 20。
    ⚠️ **抽帧的分母必须是实测帧率**（`effective_source()`）：相机宣称 30 实际 20，
    拿 30 当分母会把 20 抽成 13.3（2026-11-25 现场"配 20 出 13.4"就是它）。
    ⚠️ **链路探测不许 spawn `ip route get`**：每 5 s 一次会把广角从 20 拖到 13.4。
    **没人看就不转码**（只留 1 帧/秒原图给 `/snapshot.jpg`）。
  - 回归：`tests/test_mjpeg_wide_camera.py`（21 例）+ `tests/test_page_camera_switch.py`（8 例）。
  - 🔊 **音频：有麦克风、没有喇叭（2026-11-29 实机查清）**
    - 声卡：`card0 = HDA Intel PCH / ALC269VC`（只有 `Headphone Jack` + `Mic Jack` 两个插孔项，
      **没有 `Speaker` 混音项 → 主控没有内置喇叭**，出声只能走 3.5mm 复合孔或 HDMI）；
      `card1 = Xitech 5MP USB Camera / USB Audio` → **广角相机自带麦克风**。
    - ⚠️ **广角相机的麦克风必须按立体声采集**：`arecord -D plughw:1,0 -c 2 -r 48000` 正常
      （安静房间 RMS≈176、DC≈−103）；**`-c 1` 是坏的**（DC 偏移 −17000、RMS 2 万、峰值顶满）。
      `hw:1,0` 直连则全零。PulseAudio 里的源就是
      `alsa_input.usb-Xitech_5MP_USB_Camera_20250923107-02.analog-stereo`。
    - 3.5mm 两个插孔当前都**没插**（`Mic Jack`/`Headphone Jack` = off）；插上耳麦后 PulseAudio
      的 analog 输出 profile 才会从「不可用」变可用。
    - `fwr_voice/tts.py` 走 `aplay`（可 `-D` 指定设备），所以**喇叭插 3.5mm 孔后
      `aplay -D plughw:0,0` 直接能播**，不必改代码；蓝牙音箱则走 A2DP（AX201，延迟 150~300 ms）。
  - 🔌 **USB 口重排后的三条固定路径规则（2026-11-28 实机踩过，详见 `docs/hardware/vision.md` §3.9.3）**
    1. **电池表 CH340 的 udev 软链接钉在物理口**（`KERNELS=="3-2.3"`）：换口就要改
       `/etc/udev/rules.d/99-fwr-serial.rules`，否则 `/dev/jsy_meter` 消失 → 手机不显示电量；
       两个 CH340 ID 相同且无序列号，只能靠物理口区分。
    2. **ESP32 必须插板上丝印 `USB` 的 Type-C 口**：插 `UART` 口会枚举成 `10c4:ea60`
       （和雷达同芯片），`base_bridge` 只认 `usb-Espressif_USB_JTAG_serial_debug_unit_...`，
       认不到就 `conn=False` → 页面「已授权（等待传感器）」。插对时 `lsusb` 有 `303a:1001`，
       `base_bridge` 每 5 s 自动重试，**不用重启服务**。
    3. **NM 的 `4g` 连接不许写死 `connection.interface-name=ttyUSBx`**：重插后编号会变
       （本次 4G ttyUSB5→ttyUSB4，ttyUSB5 变成后雷达）→ NM 报 `mismatching interface name`、
       `ppp0` 起不来。该字段已置空，让 NM 自动找唯一 modem。
  - ⚠️ **USB 供电是现场最大隐患**：8 个设备挤在 4A+1C 上，4G 模块和两路相机都在
    「USB-C → hub1 → hub2」两级级联 hub 后面，峰值接近 3 A。建议分配见
    `docs/hardware/vision.md` §3.9.3（相机/4G 直连、串口设备留 hub）。
  ⚠️ **MJPEG 服务只订 `compressed`，别无条件订原始图**（2026-11-21）：相机节点一旦看到
  原始图有订阅者，就要每帧解码 34 KB JPEG → 921 KB `bgr8` 再经 DDS 发出去
  （15 fps ≈ **13.8 MB/s**），实测把 `hp60c_uvc_node` 从 ~9% 顶到 **~90% CPU**、
  负载冲到 47，手机摇杆跟着"一卡一卡"。现在 `robot_mjpeg_server.py` 只在
  **3 秒没收到 compressed** 时才退回订阅原始图，压缩一到立刻退订。
  改动后实测：相机节点 CPU **9%**、MJPEG 15 fps、帧龄 23~49 ms。
  ⚠️ **禁止用 `ros2 lifecycle get/set` 做高频状态查询**（2026-11-21）：每次 CLI 要新起
  一个 DDS participant，**~2 s CPU**，而且负载一高就 10 s 超时
  （`collision_monitor` 日志会刷 `failed to send response to /get_state (timeout)`）。
  `chain_watchdog` 已改为**节点内 GetState 客户端异步查询**，CLI 只在服务不就绪时兜底且
  节流 120 s；原先每 15 s 两个 CLI 把 CPU 吃满，是摇杆卡顿与"安全链一直检查"的共同根因。
  `collision_monitor_forward` 卡在 `inactive` 时，CPU 降下来后
  `ros2 lifecycle set /collision_monitor_forward activate` 秒回（实测
  `Transitioning successful` / `active [3]`），恢复后 `/cmd_vel_auto_forward_filtered` 20 Hz 正常。
  页面手动模式**急停右侧 📷** 打开；地址由 `GET /api/devices/{id}/media` 下发（云端
  `JC_MEDIA_HOSTS`）。⚠️ **8080 不要用**（页面会重定向到 `/car/`）；**HTTPS 页面会拦 HTTP 视频**。
  ⚠️ **验证页面部署要看 80 端口的 `/car/`，不要看 `127.0.0.1:8080/car.html`**（2026-11-25 实测）：
  8080 上是另一套 `python3 -m http.server`（boat 项目，pid 689 常驻），它返回的是**旧副本**
  （实测 `Last-Modified` 停在 11-24 10:21、203392 B），跟 `/opt/jc/web/car.html` 无关。
  正确核对：`curl -s -o /dev/null -w '%{http_code} %{size_download}\n' http://127.0.0.1/car/`
  → 应为 **200 且字节数与本地一致**；再
  `curl -s http://127.0.0.1/car/ | md5sum` 和本地 `md5sum cloud/web/car.html` 对齐。
  nginx `location /car/ { alias /opt/jc/web/; index car.html; }`（HTTP 与 HTTPS 两个 server 块都是），
  带 `Cache-Control: no-store`（HTTP 那块有），所以手机普通刷新就能拿到新版。
- 🌡 **主控温度怎么读（2026-11-24 查清）**：`/sys/class/thermal/thermal_zone*` 在本机是
  **zone0=acpitz（恒定 27.8 °C，不是 CPU）**、zone1=iwlwifi_1（无线网卡，常比 CPU 热）、
  **zone2=x86_pkg_temp（真正的 CPU 封装温度）**。`mqtt_bridge.py` 顶部还留着一张旧的
  `TEMP_PATHS`（cpu→zone0），**它没被使用**，别照着它读。
  ⚠️ `x86_pkg_temp` 会**偶发单次虚高**：同一秒连读 20 次得到 50/51/50/68/70/50 °C，
  而当时整机 CPU 稳定 25%、功率没跳 → 那 18 °C 是采样毛刺。手机上就是「温度来回跳 10 度」
  （用户 2026-11-24 报）。现在 `read_temps()` 对每个键保留最近 5 个样本发**中位数**，
  实测 25 帧跨度只剩 **1 °C**；真实升温 2~3 s 仍跟得上。有单测 `tests/test_temp_smoothing.py`。
- 启用/关闭/回滚步骤见 `docs/agent/ros-mcp-setup.md`；不要用 `FWR_ROS_MCP_MODE=full` 连实机。

### 视觉：跟随模式的人体识别（2026-11-21 新建）

- 节点 **`person_detector`**（`ros2_ws/src/fwr_bringup/fwr_bringup/person_detector.py`，
  systemd **`fwr-vision.service`**，`After=fwr-camera`）：
  - 订阅 `/robot/camera/color/image_raw/compressed`，发布 **`/robot/vision/persons`**（`std_msgs/String` JSON，**归一化坐标**）
  - 订阅 **`/robot/vision/select`**（`{"id": N}`，N<0 取消）锁定要跟随的人
  - 模型 **YOLO11n ONNX** 在 `models/yolo11n.onnx`（11 MB，onnxruntime 跑，见下）
  - 默认 8 Hz、输入 416、conf 0.35；纯逻辑在 `vision_boxes.py`（有 11 个单测）
- ⚠️ **必须用 onnxruntime，不能 cv2.dnn**：OpenCV 4.10 解析 YOLO11 的 `Concat` 节点直接报
  `Incorrect size of input array`，模型加载不起来。实测 ORT（i5-13500H）：320→13 ms、
  **416→21 ms**、640→44 ms（4 线程）。
- ⚠️ **`session.intra_op.allow_spinning = 0` 必须设**：默认自旋让线程在两次推理之间忙等，
  8 Hz 限频也压不住，实测 vision 常驻 **319% CPU**；关掉 + 2 线程后 **~55%**。
- 手机端：模式选择器里 **「跟随模式」**，画面 + 框；点框 → `GET /select?id=N`，
  框变绿显示「目标」，再点同一框或空白处取消。框由 MJPEG 服务 **`GET /boxes`** 下发
  （1 秒没新结果标 `stale`，页面显示"没在跑"而不是冻结旧框）。
- 🔒 **选中的目标必须"粘住"（2026-11-22，用户报"选好有时变绿、有时又变白要重选"）**：
  绿框原来是 `person.id === followSel` 硬比 id，而 id 由 `assign_ids` 每帧贪心重匹配，
  人走快一点/尺度一变/漏一帧就会换号 → 页面永远对不上 → 变白，只能重新点。四道修复：
  1. `vision_boxes.pick_selected(ids, last_box)`：id 换了就用**上次的框**重新认领
     （IoU 0.05 或中心距 < 0.6·max(w,h)）；画面里**只剩一个人**时直接认他。
     认领成功即把 `sel_id` 改成新号（日志 `目标 id 重新认领：1 → 7`）。
  2. 真丢了也**补发 stale 框**（最多 1 s）：`persons[]` 里带 `stale: true` 的最后位置，
     页面画**绿色虚框**「目标（短暂丢失）」——不再瞬间变白。
  3. 页面把车端的 `sel` 当**唯一权威**（`followData.sel !== followSel` 就跟随），
     车端换号后绿框立刻跟住，不用用户再点。
  4. `person_follower` **跳过 `stale` 框**：控制侧仍走自己的 `lost_stop_s 0.8 s`
     沿用上一帧逻辑，别把"丢失"伪装成"看见"。
  单测：`tests/test_person_detector.py` 的 `test_pick_selected_*`（3 例，含"都走了"）。
- 识别之外还有跟随控制（见下段「跟随控制」）；跟随走手动通道，受底盘双门控。
- 🔁 **视觉/跟随服务生命周期：`on=0` 不停服务，只有 `leave=1` 才停**（2026-11-24 现场定版）
  - 用户报「有时候提示人体识别没在跑」。真因是**页面和服务互相拉扯**：
    旧服务端把 `GET /follow?on=0`（取消跟随 / 切后台停车）当成"停服务" →
    `systemctl stop fwr-vision fwr-follow`；可页面还在跟随模式，5 s 后 `prep=1` 又拉起来
    → 每十几秒 stop→start 一轮，vision 在重启窗口里就是"没在跑"。
  - 现在 `tools/robot_mjpeg_server.py` 的 `follow_service_target(on, prep, leave)`：
    `on=1`/`prep=1` → 起；**`leave=1` → 停**；`on=0` → **不动**。
    页面 `stopFollow()`（切走跟随模式）才发 `/follow?leave=1`。
  - ⚠️ `fwr-media` 启动时会 `_follow_services(False, force=True)`（开机不常驻视觉），
    所以**重启 `fwr-media` 会把 vision/follow 停掉**；页面在跟随模式下 5 s 内 `prep` 会自动拉回。
  - 手机提示分三种，别再混着说：`/boxes` 请求失败 → 「连不上机器人」；
    12 s 内 → 「正在启动人体识别…」；服务端 `stale` → 「人体识别暂时没有数据（可能刚启动或正忙）」。
- 🛑 **节点的 `main()` 只能关一次 rclpy**（2026-11-24）：SIGTERM 时 rclpy 信号处理器已
  `rcl_shutdown`，`finally` 再调 `rclpy.shutdown()` 会抛 `RCLError: rcl_shutdown already called`
  → 退出码 1，严重时 core-dump（fwr-vision 曾每十几秒崩一次）。写法：
  `except (KeyboardInterrupt, ExternalShutdownException)` + `if rclpy.ok(): rclpy.shutdown()`。
  `person_detector` / `person_follower` 已改；新节点照此办理。
- ⚠️ **部署要同时落到 `ros2_ws/build/fwr_bringup/fwr_bringup/`**：实机 `ros2 run` 解析到的是
  **build 副本**（`python -c "import fwr_bringup.person_detector as m; print(m.__file__)"` 实测），
  只改 `src/` 不生效。**（2026-11-29 16:00 起该目录已是 `src/fwr_bringup/fwr_bringup` 的软链，
  符号链接安装后自动同步；本条保留用于解释历史事故。）**
  2026-11-22 就因为只改了 `src/` 又把 import 行改漏（字符串 replace 没匹配上、没 assert），
  一框选目标就 `NameError` → 检测线程死掉 → 手机端显示"人体识别没在跑"。
  改完必须真发一次 `/robot/vision/select` 再抓 `GET :8081/boxes`，并
  `journalctl -u fwr-vision | grep -c Traceback` 确认没有新异常；`tests/test_person_detector.py`
  有静态回归（调用了的 helper 必须 import 过）。
- 单帧 JSON 里 `infer_ms` 是推理耗时，不是帧率。

- 🧪 **检测阈值 0.45 + 姿态二次校验（2026-11-26 用户报"杂物有时被识别人"）**
  - 现场依据：蓝筐上的塑料收纳袋，`yolo11n@416` 给的 person 分在 **0.10~0.27** 之间跳
    （阈值原来 0.35 就在旁边 → 光照/角度一变就越线 = "有时"误报）；
    `yolo11s@480` 对同一物体只有 **0.01~0.12**。
    证据图 `docs/hardware/img/yolo-clutter-fp-20261126.jpg`。
  - 现在：`person_detector` 的 `conf` 默认 **0.45**（`-p conf:=` 可覆盖），
    并且对每个检测框做 `yolo11n-pose` 二次校验（`models/yolo11n-pose.onnx`，⚠️ 大 12 MB，要单独 scp）：
    **姿态框分 ≥ `pose_conf 0.30` 且 髋/膝/踝 ≥ `pose_min_leg_kp 1`**；
    检测分 ≥ `pose_bypass_conf 0.70` 直接放行。
  - ⚠️ **不能只看关键点数量**：那个塑料袋旁边会出现 **0.9 分的关键点**，但姿态**框分只有 0.003**。
    判据必须是"框分 + 腿部关键点"两条一起。
  - ⚠️ **不能要求肩部**：用户摄像头现装在低处，靠近时只看得到腿。实测（带人图裁腿）：
    全身 0.89 分 / 下半身 **0.73**（髋膝踝）/ 近处腿特写 **0.58**（膝踝）—— 腿友好规则照样过。
  - 车端实测（2 线程）：检测 + 姿态合计 **infer_ms ≈ 30~38 ms**（8 Hz 预算 125 ms），
    `person_detector` 常驻 CPU **≈47%**。
  - 回归：`tests/test_vision_pose_gate.py`（11 例，含"杂物高分关键点但框分 0.003 必须拒"、
    "只露腿必须过"、"检测分 ≥0.70 放行"）。

- ⏱ **转弯"跟不上"= 延迟，不是转速不够（2026-11-26 定版）**
  - ω 已经到底盘硬限：跟框 `steer_wmax`、原地 `wmax`、雷达 `lidar_wmax` **全是 0.74**
    （`manual_velocity` 的 `|ω| ≤ 0.75`，再高整帧丢弃）。**不要再往这个方向调**。
  - 真正卡的是延迟链：相机 15 fps(67 ms) + **检测 8 Hz(125 ms)** + 框 EMA α=0.35(≈230 ms)
    + `w_accel 3.0`(250 ms 到满速) ≈ **0.5 s**。
  - 现在：`person_detector.detect_hz` 默认 **12**（延迟 83 ms，推理含姿态 30~38 ms，
    CPU 47%→**53.5%**；相机 15 fps 是上限）；`person_follower.smooth_alpha` 默认 **0.50**
    （EMA 滞后 1.86 帧→1 帧）。合计 ≈ **0.28 s**。
  - ⚠️ `smooth_alpha` 抬高会让框中心抖一点，**兜底是 `OscGuard`**（ω 反复变号自动收转向增益），
    别为了"顺滑"把 α 压回 0.35，也别把 OscGuard 去掉。觉得抖可回 0.40。

**跟随控制（2026-11-21 第五版，走手动通道）**
- 节点 **`person_follower`**（`person_follower.py` + 纯逻辑 `follow_core.py`，
  systemd **`fwr-follow.service`**）：订阅 `/robot/vision/persons`、`/scan_merged`、
  `/follow/enable`；发布 **`/cmd_vel_manual`** 与 `/follow/state`。
- **为什么走 `/cmd_vel_manual`**：`base_bridge` 只认 `/cmd_vel_auto_safe`（需 nav 栈）
  和 `/cmd_vel_manual`。跟随是页面发起的手动行为，manual 通道在没起导航时也通，
  且天然受 `motion_enabled` + `manual_enabled` 双门控——**代理不用、也不能替用户开门**。
- ⚠️ **远近只看"框高占画面比例"，不要再用 `fy×1.7/h` 估米数**（2026-11-21 用户实测：
  人一走近框被画面裁掉，h 卡在 1.0，估出距离永远 ~2 m → 车"该停不停"一直往前顶）。
  `stop_box_h 0.85` 停（用户 2026-11-21 晚第三次实测：85% 才停，**框 80% 时还要在动**）、
  `resume_box_h 0.81` 才重新走
  （**迟滞只有 4%**；从 75% 上调到 85% 是因为 75% 就停车会让车"停住等人"）、
  `0.82~0.85` 按比例慢走、`≤0.30` 不追只转过去看。
- ⚠️ **速度曲线（2026-11-21 两次调快，"太慢"）**：`go_box_h` **0.62 → 0.70 → 0.82**。
  最早框 0.65~0.70（最常见的跟随距离）只有 **0.19→0.10 m/s**，体感就是"一直爬"；
  现在框 ≤0.82 全速 0.29，只有最后 3%（0.82~0.85）减速。
  **改这个值比改 `vmax` 影响大得多**。
- 🚧 **前进速度的天花板是底盘给的**：`vmax 0.29` 已经是
  `manual_max_speed_mps 0.30 − |ω|·track/2` 的极限（直行）。想真正跟上走路的人（1.0 m/s 级）
  必须把 `base_bridge.manual_max_speed_mps` 提到 **0.5~0.6**（固件超速门限 700 mm/s 兜底），
  **这是底盘安全参数，须用户批准**；提了之后同时改 `vmax` / `max_wheel_mps`。
  手机摇杆不受影响（MQTT 桥另有 `max_linear_mps 0.15` 钳位）。
- **第三版行为（2026-11-21 用户提要求后加）**：
  1. **车头一直追着框**：目标偏离画面中线 > `face_ex 0.30` → **原地转向对准**（v=0，只转），
     人从车旁走过去时车头会跟着转，不会盲目前冲；
  2. **太近就后退**：框高 ≥ `back_box_h 0.92`（人贴到车头）→ 后退 `back_vmax 0.22 m/s`（2026-11-26 由 0.12 上调），
     退到 `back_release_box_h 0.85` 才停（迟滞），**边退边按框位置转向**；
  3. **后退也避障**：`scan_metrics` 同时算**车尾走廊**（同一 ±0.22 m 走廊，`lon<0`）。
     车尾 0.60 m 内开始减速后退，**0.30 m 内（`back_hard_m`）禁止后退**，改成
     `rear_blocked` = 原地转向（用户原话"后面很靠近障碍物就原地转向就好"）；
  4. 底盘侧还有一道：`base_bridge` 的 `/base/rear_blocked`（车尾超声）为真时直接拒绝倒车指令，
     日志 `后退被车尾超声守卫拦截`——两道都过才退。
  5. **穿门框（第四版，2026-11-21 用户报"出门框卡在门框上"）**：
     **门框在车身走廊（±0.22 m）外面**（横向 0.4~0.6 m），走廊避障根本看不见它；
     人走太快时跟着框转，车角一扫就顶在门框上。现在 `passage_metrics()` 专门在
     **走廊外侧**找两侧边界：车前 1.1 m 内左右都有边界、净宽 **0.55~1.05 m** 就算"门洞"
     （走廊 1.2 m、大厅都不会误判），此时：
     - **改瞄门洞中心，不看画面的框**（`gate_pass`，v ≤ 0.18 m/s，|ω| ≤ 0.45）；
     - 中心偏 > **7 cm** 就**先原地站正**（`gate_align`，v=0），站正了再进；
     - 门洞里有人挡（框 ≥85%）→ 停，不硬挤；
     - 门洞信号消失后再保持 **0.35 s**（`gate_hold_s`）才退出，防阈值抖动。
     ⚠️ **符号**：雷达 y>0 是车**左**边，门洞中心偏左要**左转**（ω>0），
     和跟框那条 `ω = -kp·(框中心-0.5)` **相反**，写代码时别照抄（单元测试钉死了这条）。
  6. **近障碍先对准再走**：车头 0.80 m 内有东西时，"先对准再走"的门槛从 30% 收紧到
     **12%**（`align_first_ex`），避免"一边转一边前进"切内角撞门框。
  7. **门内丢人 → 先出门再找人（第五版，2026-11-21 用户要求）**：
     人比车快，出门时人先消失在画面里；以前一丢人就停车，**卡在门框中间**。
     现在门洞还在 + 目标丢失 + 记得人最后在画面哪一侧 → `gate_exit`：
     **继续按门洞中心低速（0.18 m/s）把门走完**（未对中先 `gate_align`，走廊有障碍照样停），
     最多 `gate_exit_max_s 4 s`；门洞消失（= 已出门）→ `search`：
     **原地按"最后看到人的那一侧"转身**（人在右边 → ω<0 右转，0.50 rad/s 转 2.5 s ≈72°），
     人一回到画面立刻恢复正常跟随。⚠️ 丢人时**不知道人在哪一侧**（一直居中）就不自己乱走，
     保持原来的"直接停"。
  8. **整车出门才算出门（第六版，2026-11-21 用户："前雷达出去不等于车出去，我还有后雷达"）**：
     前雷达在车头（+0.21 m），它刚过门线时**车尾还在门框里**（车长 0.46 m），
     原来一到"前雷达看不到门框"就原地转身找人 → 车尾/车角刮门框。
     现在 `door_metrics()` 用 **360° `/scan_merged`**（前+后雷达）在车身两侧
     横向 **0.28~0.80 m** 找门框点（两侧都有、净宽 0.5~1.35 m 才算"门线还在"），
     给出门线的纵向位置 `front_lon`；**只有 `front_lon < -(扫掠半径 + 0.10) = -0.415 m`**
     才算整车出去，这时才允许 `search` 原地转身。判定用 `follow_core.door_clear()`。
     ⚠️ **2026-11-22 用户第二次报「没完全出来就转向」**：旧阈值只减车尾
     （`-(0.23+0.06) = -0.29`），但原地转身时**车尾角点**扫到
     `hypot(0.23, 0.215) = 0.315 m`，比车尾还靠后 8.5 cm → 门线在 -0.30 时转身就蹭门框。
     现在阈值 = `-(hypot(body_rear_m, body_half_width_m) + door_clear_margin_m 0.10)`
     = **-0.415 m**（车尾后面约 18 cm）。另外两条配套修正：
     * `gate_exit` **不再要求 `gate_hold`**：车快出去时前雷达已经看不到门洞，
       旧写法会落到 `no_target` **停在门框里**，门线永远退不到车尾后面（死锁）。
     * `door_metrics` 返回 `None`（遮挡/超出 ±1.3 m 视场）时**不再立刻算"出去了"**，
       沿用最近 `door_lost_hold_s 0.6 s` 的测量，超时才算真出去。
     车尾还在门里时 `gate_exit` **继续沿门洞中心直出**（0.18 m/s），
     `/follow/state` 多三个字段 `door_lon` / `door_clear` / `door_thresh`。
     ⚠️ 别退化成"只看前雷达"：`passage_metrics()` 只搜 `lon ≥ 0.15` 的正前方，
     它看不到身后的门框，**必须配 `door_metrics()` 一起用**。
  决策顺序：**门口丢人先出门（车尾没出完继续直出）→ 整车出门后找人（gate_exit/search）** → 其它丢人停 →
**门前/门内先对中（gate_align/gate_pass）** → 偏太多原地转 →
  贴脸后退/车尾挡住原地转 → 到停距停 → 太远只转 → 车头走廊障碍停/减速 → 按框高给速度。
- ⚠️ **避障必须用"车身走廊"而不是角度锥**：旧写法取 ±30° 最小距离，门框在门两侧
  （0.5 m 处 ±35°、横向 0.29 m）会被当成障碍 → **人出门后车出不了门**。
  现在 `scan_metrics` 只把横向 |lat| ≤ **0.22 m**（车身半宽 0.215 + 5 mm）的点算障碍，
  走廊内 0.35 m 停、0.60 m 降速。侧向 ±30~70° 仍只看距离，用于判断"能不能转"。
- 参数（全部**跟随专用**，不动 `real_nav2.yaml`）：`vmax 0.38`、`wmax 0.74`、
  `yaw_kp 2.4`（第七版 PD；第一版 2.2 跟不住人横走、第三版 3.5 又摆，取中间）、
  `yaw_kd 0.9`、`v_accel 0.60`、`w_accel 3.0`、
  `corridor_m 0.22`、`front_hard_m 0.35`、`front_slow_m 0.60`、
  `side_clear_m 0.30`、`lost_stop 0.8`、`lost_abort 3.0`、
  `face_ex 0.30`、`back_box_h 0.92`、`back_release_box_h 0.85`、`back_vmax 0.22`（2026-11-26 上调，随前进一起算单轮包络 0.287 < 0.29）、
  `back_hard_m 0.30`、`back_slow_m 0.60`、`follow_hz 20`、`smooth_alpha 0.50`（2026-11-26 0.35→0.50）、
  `max_wheel_mps 0.38`、`track_m 0.317`、`yaw_kd 0.9`、`steer_wmax 0.74`、
  `gate_look_m 1.10`、`gate_half_span_m 1.20`、`gate_min_gap_m 0.55`、`gate_wide_m 1.05`、
  `gate_align_m 0.07`、`gate_kp 2.5`、`gate_wmax 0.45`、`gate_vmax 0.18`、`gate_hold_s 0.35`、
  `align_first_m 0.80`、`align_first_ex 0.12`、
  `gate_exit_enabled True`、`gate_exit_max_s 4.0`、`search_turn_s 2.5`、`search_wmax 0.50`、
  `body_rear_m 0.23`、`body_half_width_m 0.215`、`door_clear_margin_m 0.10`、
`door_lost_hold_s 0.6`、`door_lat_min_m 0.28`、`door_lat_max_m 0.80`、
`stop_box_h 0.85`、`resume_box_h 0.81`、`go_box_h 0.82`。
- **死手开关**：页面 1 s 发一次 `/follow/enable`，节点 **3 s 收不到就停车**
  （2 s 太紧，丢一次心跳就停一下）；
  切模式/切后台/关页面都会主动发 `on=0`，并补发 2 s 零速度。
- 手机端：画面下方还有**小摇杆（104 px）**，一碰就退出自动跟随、交给人手动开。
  ⚠️ 两个摇杆**必须共用同一套 `jx/jy/joyActive`**：真正负责 20 Hz 重发的只有
  `sendTimer`（它只看这三个变量）。小摇杆若另存 `fjx/fjy`，按住不动时一条指令都不发，
  底盘 TTL(800 ms) 到点就停 → 手感"一卡一卡"（2026-11-21 用户报，手动模式正常）。
  另外 `on=0` 之后跟随节点只补发 **0.3 s** 零速度（心跳超时才补 2 s），
  否则会和刚接管的摇杆抢 `/cmd_vel_manual`。
- 🚨 **两张"底盘硬限"必须永远满足，否则整帧被丢 = 页面显示正在转向但车不动**
  （2026-11-21 用户报"显示正在转向，实际车没动"，实机日志确认 45 次
  `Rejected out-of-range manual velocity（v=0.000 w=0.900 …）`）：
  1. `|ω| ≤ 0.75` —— `base_bridge.manual_velocity()` 硬限。第二版把 `wmax` 提到 **0.9**，
     `facing`（原地转向）每次都超限被丢，所以"说在转、其实一动不动"。
     现在 `wmax 0.70`，并且 `limit_pair()` 里再夹一道 `|ω| ≤ 0.74`。
  2. **单轮包络** `|v| + |ω|·track/2 ≤ manual_max_speed_mps`（**0.30**）。
     `v=0.25` 配 `ω=0.6` 就是 `0.25+0.079=0.329 > 0.30` → **一样整帧被丢**，
     前进中一转弯就丢帧（这也是"一卡一卡"的一个来源）。
     `limit_pair()` 保 ω、按剩余预算收 v（`max_wheel_mps 0.29` 留 1 cm/s 余量），
     实测 `v=0.25,w=0.63` → 出版 `v=0.207`，不再被丢。
  ⚠️ 改 `vmax`/`wmax`/`back_vmax` 之前先算这两条；`limit_pair()` 是最后一道闸，
  **不要为了"转得更快"把它去掉**，要快就把 `manual_max_speed_mps` 提上去（需用户批准）。
- 🧭 **转向用 PD + 自动阻尼（第七版，2026-11-21 晚，用户报"直线跟随时一直左转右转"）**：
  1. **纯 P 换 PD**：`steer(err, err_dot)` = `-(kp·e + kd·err_dot)`，
     `yaw_kp 3.5 → 2.4`、新增 `yaw_kd 0.9`。阻尼项**只许收力**（夹在 `-0.7×P ~ +0.3×P`），
     否则 `-kd·err_dot` 会反号把车拽向反方向（实测 err=+0.10、dot=-0.5 会输出 +0.35）。
  2. **死区 0.05 → 0.06**，`err_dot` 用**平滑后**的框中心算（原始框每帧抖 1~2% 会把 d 项变噪声）。
  3. **跟随时 ω 上限 `steer_wmax 0.42`**（原来直接吃满 `wmax 0.70`）；偏到画面边上
     （`|err| > face_ex`，要原地对准）才允许满 0.70。
  4. **`OscGuard` 自动阻尼**（`follow_core`）：盯观测量而不是模型 —— **2 s 内 ω 变号 ≥3 次**
     就按 0.6 比例收转向增益（下限 0.35），稳住后每秒恢复 0.12。只在
     `following/obstacle_slow` 生效（`facing/gate/search` 要满速转，不能收）。
     `/follow/state` 新增 `osc_gain`、`err_dot` 便于现场判断：
     `osc_gain` 长期 <1 说明车一直在摆，这时该降 `yaw_kp` 或查底盘。
- 📚 **开源参考（2026-11-21 调研，用户要求"去网上找开源资料"）**：
  - [`Pramod-Gurav/ros2-rgbd-person-follower`](https://github.com/Pramod-Gurav/ros2-rgbd-person-follower)：
    YOLO+深度 → IoU 跟踪 → **角速度 PID + 线速度 PID**，配置 `angular_kp 0.004/px`、
    `ki 1e-4`、`kd 1e-3`、`horizontal_deadzone 30 px`、`ema_alpha 0.2`、输出 ±1.0 rad/s，
    PID 带积分限幅/输出饱和/`reset()`。**我们照它的结构**（死区+EMA+PD+输出限幅），
    但满幅等效增益比它更低（0.004×640≈2.6 rad/s vs 我们 2.4 且带阻尼）。
  - [`atom-robotics-lab/Person-Follower`](https://github.com/atom-robotics-lab/Person-Follower)：
    ROS2 差速底盘跟随仿真，同样的"框中心 → 角速度、框高/深度 → 线速度"分层。
  - [`skunal3318/ros2_person_follower`](https://github.com/skunal3318/ros2_person_follower)：
    YOLOv8 + **比例控制** + rosbridge/Three.js 面板（和我们的架构最接近）。
  - 结论：这类项目**都用"框中心误差 → PID/PD"**，没有一个用纯 P 高增益；
    共同套路 = 死区 + 输入 EMA + 输出限幅/饱和 + （可选）积分抗风。
- ⚠️ **页面"显示跟随中但车不动"的两种真凶**（2026-11-21 实机两次踩）：
  ① **底盘整帧丢弃**——`v/ω` 超 `base_bridge` 硬限（最常见的是轮距用错，见上）；
  ② **运动门/急停**——`motion_enabled` 或 `manual_enabled` 关着，指令全部被静默丢弃。
  现在节点订阅 `/odom` 自检：命令 `|v|>0.06` 持续 **1.5 s** 而里程计 `<0.03 m/s`
  → `/follow/state` 置 `nomotion: true`，页面提示行直接红字
  「⚠ 指令已发但车没动（查运动门/急停）」。**它只报警不干预**，别改成自动停车。
- ⚠️ **画面黑屏但框还在 = MJPEG 连接断了，不是识别坏了**（2026-11-21 用户报）：
  人体框走画布（数据来自 `/boxes`），视频走 `<img src=/video>` 的 multipart 长连接，
  两条连接互不影响。iPhone 切后台/切网、媒体服务重启，长连接会被静默掐断 →
  画面全黑 + 破图标，以前只能刷新页面。现在页面自带**断流自愈**：
  `onerror` 重连、每 2 s 查 `naturalWidth === 0`、`visibilitychange`/`pageshow` 回来重连、
  连续失败 3 次**重新问 `/api/devices/<id>/media`**（地址可能过期），重连间隔限 1.5 s
  （iOS 同域最多 6 个并发连接），提示行显示"画面断了，正在自动重连…（车照常跟随）"。
  摄像头页 `#camImg` 同样处理。**改视频相关代码时别把这段删掉**。
- ⚠️ **跟随"一卡一卡"的四个根因（2026-11-21 全部修掉，别再引入）**：
  1. **刷新率**：`follow_hz` 必须 **20 Hz**（和手动摇杆同频），10 Hz 对固件速度环太粗；
  2. **检测掉帧**：`person_detector` 8 Hz，YOLO 偶尔漏一帧。漏帧时节点**沿用上一帧的框**
     继续控制（最多 `lost_stop_s` 0.8 s），不加这一段就是"每漏一帧急刹一次"；
  3. **阈值抖动**：`stop 0.85 / resume 0.81` 迟滞；
  4. **框抖动**：框高与框中心做 **EMA（alpha 0.35）**，转向死区放宽到 ±5%。
- 验证：`pytest tests/test_follow_core.py`（**65 例**）+ 黑盒 `tools/sim_follow_check.py`
  （隔离 `ROS_DOMAIN_ID=42`，**22 场景**：0.29 m/s、w=-0.63（v 自动收到 0.190）、
  走廊 0.3 m 停、**框 90% 停 / 框 80% 继续跟**、宽门口正常走、检测掉帧 0.4 s 不急刹、
  **框 95% 后退 v=-0.12**、
  **车尾 0.15 m 只原地转**、**人贴边缘原地追框**、
  **正对门洞低速直穿 v=0.18**、**门洞偏左先站正 w=+0.24**、**门里人偏右不跟框转**、
  **门里丢人继续出门 v=0.18**、**出门后右转找人 w=-0.50**、
  **车尾还在门里 → 继续直出 v=0.18 不转身**、**整车出门 → 转身找人 w=-0.50**、
  **门线只到车后 0.34 m → 继续直出（旧判据会在这就转身）**、
  **目标左右摆→osc_gain 收到 <0.7**、**稳定跟随→osc_gain 恢复 >0.9**、
  **里程计不动时报 nomotion**、心跳停）。⚠️ **黑盒前先杀掉上次遗留的 42 域实例**，
  否则多个节点同时发速度，读到的还是旧值（2026-11-21 踩过）。
  **2026-11-22 08:24 实测 21 场景全 PASS**；**09:05 加 Q2 后 22 场景全 PASS**
  （S `osc_gain=0.46`、T 恢复到 1.0、Q2 `gate_exit v=0.180`），
  `fwr-follow` 08:27 重启后 `/followstate` 已带 `osc_gain/err_dot`，
  启动日志打印 `转向 PD kp 2.4/kd 0.9（跟随 ω≤0.42）`。实车跟随**仍待用户实跑**。

### 实机导航已验证参数快照（2026-11-02，四房间实景）

**已跑通完整两点导航**，以下组合可直接复用：

| 参数 | 值 | 备注 |
| --- | --- | --- |
| `inflation_radius` | **0.48** | 0.45 实测离墙 0.10 m；0.48 更居中 |
| `cost_scaling_factor` | 1.2 | 衰减慢，贴墙更贵 |
| `cost_travel_multiplier` | 8.0 | 调 20 无效果，别动 |
| `desired_linear_vel` | 0.15 | 直线速度 |
| `rotate_to_heading_angular_vel` | 0.6 | 转 90° 约 2.6 s |
| `max_angular_accel` | 4.0 | 转弯不顿挫 |
| `use_regulated_linear_velocity_scaling` | **false** | ⚠️ 开 true 会让车完全不动 |
| `front_stop` 深度 | 0.32~0.38 | 比车体前缘 0.30 留 2~8 cm |
| `dilate_cells`（map_seal） | 1 | 2 以上会把门洞挤窄导致规划失败 |
| `map_publish_period` | **0.0** | ⚠️ 必须显式写，否则 30 Hz 重发冲垮 AMCL |
| `track_unknown_space` | false | true 会让全部路径规划失败 |
| BT `number_of_retries` | 6 | 2 时 0.6 s 就放弃 |
| `auto_initial_pose.max_score_m` | 0.15 | 0.10 会拒绝 0.127 m 的正常匹配 |

**控制 / 行为树（v1.0 定版）**
- `angular_dist_threshold` **0.6**（RotationShim 转向阈值；0.35 时门口
  每个弯都停下原地转，实测 150 s 内 4 次线速度归零 → 门口"特别慢"）
- `use_velocity_scaled_lookahead_dist` **true**
- BT `RateController` **0.5 Hz**（⚠️ 1 Hz 时远处目标要 1040 ms 规划，
  刚算完就被取消 → "点开始就结束"）
- `bt_loop_duration` **50 ms**（100 Hz 会被饿死，报 `tick rate exceeded`）
- `xy_goal_tolerance` **0.4**（规划器会把落在膨胀区的终点吸附 0.34 m）
- 选择器：角速度符号容差 **0.05 rad/s**；方向变化**不清空**回执缓存
  （这两条是"一卡一卡"的两个根因，见 AGENT_LOG）

**速度平滑器（2026-11-03 定版，用户确认"好点了"）**
- `max_velocity = [0.15, 0.0, 1.0]` —— 必须与 controller 的 `desired_linear_vel`
  一致。原来写 0.12，把指令**永久截断**，车从来没跑到过 0.15。
- `max_accel = [0.35, 0.0, 4.0]` —— 上限从 0.12 提到 0.15 后，控制器的
  ±0.02 波动会原样传到电机（直线"一卡一卡"）。把加速度限制降到 0.35
  等于补回低通滤波，速度不变但变化更绵。

> ⚠️ **未解之谜（留给后续）**：`/cmd_vel` 均值 0.142，而 `/odom`
> 均值 0.231（高 63%）、标准差 0.11（是指令的 5 倍）。
> 但另一次 1.5 m 直线测试里 odom 只报 1.264 m（偏低）。
> 两者矛盾，说明**里程计标度可能有问题**（轮径/每圈计数/轮距）。
> 影响：Nav2 的"走了多远"判断不准，goal 容差可能提前触发。
> **建议专门做一次卷尺标定**（直行 2 m，对比 odom 与实测）。

**底盘速度补偿（v1.2 定版）**
- `base_bridge.wheel_speed_scale = 0.66` —— 固件速度环**稳态偏高 1.5 倍**
  （下发 141 mm/s，固件自己也报 214 mm/s，说明它知道但积分下限为 0 无法下修）。
  在 ROS 侧按固定比例补偿；**v 与 ω 同比缩放，转弯半径不变**。
  ⚠️ **固件重新标定后必须把它改回 1.0**。
- ⚠️ **不要单独放开固件积分的负下限**：试过 `clamp(-0.30, 0.30)`，
  速度环收敛了（141→143.7）但**前馈仍偏高**，两者抢权导致极限环振荡
  （实测车速 0↔0.46 m/s、80 s 内 12 次停走）。要改就**同时**把前馈
  `0.22+0.0035v` 降到 ~`0.22+0.0022v`，并做台架测速。

**碰撞监控 / 代价地图（2026-11-02 最终）**
- `front_stop` 深度 **0.32~0.38**（半宽 0.24，3 点触发）—— 浅于 0.30 会撞
- `front_slow` 横向 **±0.22**、深度 **0.30~0.50**、`max_points 3`、`slowdown_ratio 0.8`
  （深度 0.75 时穿过门会扫到"对面门框"→ 持续扣 20% 速度）
  （±0.30 / 1 点时会因侧墙和门框误触发，一次跑动 7 次）
- `local_costmap.plugins = [obstacle_layer, inflation_layer]`
- `footprint_padding 0.02`

> ⚠️ **这四个"手感"参数一次只改一个**：`angular_dist_threshold`、
> `use_velocity_scaled_lookahead_dist`、`inflation_radius`、`front_stop.max_points`。
> 2026-11-02 一起改（0.35→0.7、true→false、0.48→0.50、3→6）后出现
> **起步即原地来回转**；全部回退后立刻恢复正常。改一个、跑一次，再动下一个。

## 3.97 🔒 参数冻结规则（2026-11-04 用户明确要求）

**用户原话：「把这些参数都记下来，不要随便修改，后面改的时候一定要经过我批准」**

### 硬规则（违反即为事故）
1. 下列参数**未经用户在当次会话里明确批准，一律不许改**（包括"顺手优化"）。
2. 需要改时：先说清**改哪个、从多少改到多少、为什么、预期效果、如何验证**，
   等用户确认后再动手。
3. 一次只改一个，改完必须实机验证并把数字写进 `docs/AGENT_LOG.md`。
4. 有护栏测试守着的值（见各节注释）**连提议都要先说明为什么护栏允许**。

### 冻结清单（v1.4 实际运行值）
**导航 `config/real_nav2.yaml`**
| 参数 | 值 |
| --- | --- |
| `FollowPath.desired_linear_vel` | 0.20 |
| `FollowPath.lookahead_dist` / `min` / `max` | **0.55** / 0.40 / 0.85 |
| `FollowPath.angular_dist_threshold` | 0.6 |
| `FollowPath.rotate_to_heading_angular_vel` | **0.55** |
| `FollowPath.max_angular_accel` | 4.0 |
| `FollowPath.use_regulated_linear_velocity_scaling` | false |
| `FollowPath.use_cost_regulated_linear_velocity_scaling` | **false** |
| `inflation_radius`（全局/局部） | 0.48 |
| `cost_scaling_factor` | 1.2 |
| `footprint_padding` | 0.02 |
| `xy_goal_tolerance` | 0.4 |
| velocity_smoother `max_velocity` / `max_accel` | [0.20,0,1.0] / [0.35,0,4.0] |
| BT `RateController` | 0.5 Hz |

**碰撞监控 `config/real_collision_monitor_forward.yaml`**
| 参数 | 值 |
| --- | --- |
| `front_stop.points` | [0.32,0.22, 0.38,0.22, 0.38,-0.22, 0.32,-0.22]（半宽 **0.22**，护栏下限）|
| `front_slow.points` | [0.30,0.22, 0.50,0.22, 0.50,-0.22, 0.30,-0.22] |
| `stop_pub_timeout` | **600.0**（2026-11-20 批准 18→600；护栏允许 17.0 ≤ value ≤ 600.0）|
| `source_timeout` | 0.6 |

**底盘 `base_bridge`**
| 参数 | 值 |
| --- | --- |
| `wheel_speed_scale` | **0.66** |
| `sensor_timeout_s` | 0.5 |

**探索器 `frontier_explorer`（导航侧）**
| 参数 | 值 |
| --- | --- |
| `stuck_cancel_s` | 2.5 |
| `max_stuck_retries` | 2 |

**建图侧（`real_auto_mapping.launch.py` 传给 room_explorer 的）**
| 参数 | 值 |
| --- | --- |
| `escape_after_failures` | 9999 |
| `replan_s` | 1.5 |
| `use_room_gate` | False |

## 3.99 🔐 部署 / 启动必须逐次经用户同意（2026-11-24 用户明确要求）

**用户原话：「下次每次部署和开始的时候都要经过我同意」。**

### 硬规则
1. **部署**：任何把代码/页面/配置送到车端或云端的动作（`scp` / `rsync` / `cp` 到
   实机或 ECS、写入 `/home/boat_control/`、`/opt/jc/web/`、覆盖 systemd 单元等），
   **先在对话里说清「改哪个文件、送到哪里、影响什么」，等用户回「可以」再执行**。
   改动前的备份照旧要做（`*.bak.<时间戳>`）。
2. **启动**：任何 `systemctl start/restart/enable/stop`、`ros2 launch` / `ros2 run`、
   拉起服务或节点的动作，**同样先经用户同意**（含"顺手重启一下"）。
   读操作（`status` / `journalctl` / `ros2 topic echo` / `param get`）不受限。
3. **代码编写/测试**不算部署，但**"开始某项任务"前要先说明方案**并得到用户点头
   （结束语里明确问"现在开始吗"）。
4. git 仓库内的 **commit / push 仍授权**（本会话既有授权），它不等于部署到实机。
5. 违反后果：用户在现场看不到变化原因、或车在无人看护时被重启。
   **一次只做用户点头的那一项，做完汇报，再问下一项。**

## 3.975 🧹 全局代价地图：障碍层**保留** + 空闲时周期清空（2026-11-07 定版）

> 2026-11-05 曾把全局障碍层**删掉**（治"幽灵障碍"），结果**路上新出现的障碍不会被绕行**：
> 规划器看不到动态障碍，车只会被 `front_stop` 停住干等。**已回退，不要再去掉。**

现在 `global_costmap.plugins = [static_layer, obstacle_layer, inflation_layer]`。

### 污染物怎么治：周期清空
`frontier_explorer` 的 `costmap_clear_period_s`（默认 **10 s**）在两个代价地图上调用
`ClearEntireCostmap`，**只在空闲时执行**（导航中清空会在重规划那一帧把动态障碍一起清掉）。
清空后下一帧扫描立刻重新标记当前真实障碍，只有"车身后方永远扫不到的陈旧标记"被彻底清除。

### 实测（2026-11-05）
- 致命格：真墙 4007 / 墙旁 1 格 1 / **幽灵 1（≈0%）**
- 判断幽灵必须用 **`cost == 100`**；用 `>= 65` 会把**膨胀区**误算成幽灵（踩过两次）。

## 3.976 🧭 多点导航的四个"提前结束"陷阱（2026-11-05~07，都已修）

`frontier_explorer._start_multi_point_goal` 的分支规则（**改这里之前先读完本段**）：

| 陷阱 | 现象 | 现在的处理 |
| --- | --- | --- |
| 终点离**车**近 | goal checker 立刻判到达 | `tail_gap < fixed_route_tail_gap_m`（2.5 m）→ **逐段执行** |
| 终点离**路线起点**近（闭环）| 车去起点路上路过终点 → 判到达 → 后面点全跳过 | `loop_gap < 2.5 m` 同样改**逐段执行** |
| 路线首点就在车身上 | through-poses 零长度首段 → 车原地打转 | `route_skip_near_m`（0.6 m）剔除，**但终点永不剔除** |
| 规划失败（如 `Starting point in lethal space!`）| 行为树重试 6 次后 abort → 整条路线结束 | `_finished` 里清空代价地图并**重派同一段**，最多 `max_stuck_retries`（2）次 |

### 相关参数（v1.7 实际值）
| 参数 | 值 | 说明 |
| --- | --- | --- |
| `fixed_route_tail_gap_m` | 2.5 | 终点距车/距起点小于它 → 逐段执行 |
| `route_skip_near_m` | 0.6 | 剔除车已站住的**非终点**路线点 |
| `costmap_clear_period_s` | 10.0 | 空闲时周期清空代价地图 |
| `reverse_pause_enabled` | True | 后退让位期间暂停任务（不中止） |
| `max_reverse_episodes_per_leg` | 2 | 同一点让位超过它 → 跳过该点 |
| `max_stuck_retries` | 2 | 导航失败后清代价地图重试次数 |

### "停止/继续"的正确语义（2026-11-07）
- 停止只**挂起**任务：`_fixed_goals` / `_multi_points` 和段索引都保留。
- 继续走 `/explore/resume`，**按节点记住的进度**接着走本该走的那一段；
  面板只有在节点说"没有可继续的路线"时才按路线重发。
- 一次穿过（through-poses）模式继续时要**重置派发计数**（`sm.reset_dispatched()`），
  否则状态机认为"已走完"立刻停。

## 3.977 🧍 后退让位（trail_reverser）状态：**默认开启**（2026-11-20 起）

- `real_navigation.launch.py` 的 `trail_reverser` 默认值 = **true**，手机端「开始导航」
  起的栈里 `/trail_reverser` 会运行（2026-11-20 现场核对：节点在、`enabled=True`）。
- 触发条件（全部满足）：功能启用 / 车尾不近障 / **左右两侧都 < 0.5 m**（用 `max` 判，
  原来左右混一起取 min 是错的）/ 前方被挡 ≥1 s / 轨迹 ≥0.5 m / 冷却 5 s。
  - **"被挡"的判据（2026-11-20 修）**：除"过滤后速度≈0"外，新增
    `no_forward`——原始指令想前进（`raw.linear.x > 0.02`）但过滤后线速度≈0
    （方向安全选择器把"前进+转向"改判成纯原地转）也计为被挡。
    此前这种情况 `blocked_for_s` 永不累计 → 车头顶墙只会左右转、不后退。
- 后退 0.08 m/s，沿记录轨迹；任意一侧 ≥0.9 m、车尾 <15 cm、1.2 m、10 s 任一满足即结束。
- **收工余量**：`backup_front_clear_m`（默认 **0.60 m**）——车头净空 ≥
  max(`front_need_m` 0.45, 0.60) 才判定"能转了"收工；此前只留 4 cm（0.45），
  退完立刻又贴墙。
- 与任务的关系：发布 `/reverse/active`；explorer 看到后**暂停**任务，结束再恢复；
  同一点让位 >2 次 → 跳过该点（逐段：`skip_leg`；through-poses：删最近点）。
- ⚠️ 该链路**只有单元测试与独立域模拟**（`tools/sim_reverse_chain_*.py`，需 `ROS_DOMAIN_ID≠0`），
  **尚未实机验证**。

## 3.974 🔧 建图匹配坐标翻转（2026-11-05，严重 bug）

`auto_seed_core.score_pose` 用 `height-1-(y-origin)/res`（图片行序）索引 OccupancyGrid，
把地图**上下镜像** → 自动播种把车放到镜像位置（每次启动落在相距 7~13 m 的点）。

- 证据：同一扫描/地图，不翻转残差 0.120 m @ (-0.10,-0.80)（= 用户手动摆的位置）；
  翻转残差 0.123 m @ (6.20,-9.80)（= 播种结果）。
- 修复后：`match 0.009 m -> (-0.14,-0.91,-75°)`，**贴墙率 98%**（修复前 1~3%）。
- 新增检查：贴墙率 ≥60%、未知区 ≤20%、位置必须在空闲区且有 10 cm 净空；
  任一项不过就**拒绝播种**，等人工 2D Pose Estimate（手动位姿现在不会被覆盖）。
- 回归测试：`test_auto_seed_convention.py` 钉死行序约定。

## 3.96 ⭐ v1.4 定版（2026-11-04，解决"过门慢 / 门口卡住"）

v1.3 之后的改动（都已实车验证）：

### 参数
| 参数 | v1.3 | **v1.4** | 原因 |
| --- | --- | --- | --- |
| `front_stop.points` 半宽 | 0.24 | **0.22** | 0.24 比车体(0.215)宽 2.5 cm，门框落进矩形角点 → 42 次停车 |
| `FollowPath.lookahead_dist` | 0.60 | **0.55** | 前视太远切内弯、贴门框 |
| `FollowPath.rotate_to_heading_angular_vel` | 0.6 | **0.55** | 掉头过冲差点撞门框 |
| `FollowPath.use_cost_regulated_linear_velocity_scaling` | true(默认) | **false** | **过门慢的主因**：车身两侧同时落在门框膨胀区 → 代价饱和 → 降速 |
| `stop_pub_timeout` | 18.0 | **18.0（不变）** | 试过 2.0 被两条护栏测试否决（需 ≥17 s 让 Nav2 进度检查放弃目标） |

### 代码
- `frontier_explorer`：监控持续压零 **2.5 s 且停车框确认为空**（数 /scan 落在框内的点数）
  → 取消当前目标并**自动重试**（`max_stuck_retries=2`）。
  真障碍不会被误判取消；只有 `stop_pub_timeout` 残留才重试。

### 实测（v1.4，一趟导航）
```
front_stop 触发        0 次        （v1.3 前 42 次）
行进速度均值           0.196 m/s   （上限 0.20，门口不再掉速）
侧向净空 10%分位       0.43 m      中位 0.94 m
卡住/重试              0 次
目标                   2 次全部 succeeded
```

### 多点导航（2026-11-04 实车验证通过 ✅）
- 闭环路线（终点离车 <1 m）→ 自动改**逐段执行**，实测 6 段全部走完
  （日志：`终点距车仅 0.35 m（闭环路线）→ 改为逐段执行 6 段`）
- 终点 >1 m 的普通路线 → `NavigateThroughPoses` 一次穿过，途经点不停车
- 运行中卡住 0 次、重试 0 次

### 明天的注意点
- 改这些值之前先看本节：`front_stop` 半宽**不能小于 0.22**（有护栏测试守着，
  是车体 0.215 + 5 mm）；`stop_pub_timeout` **不能小于 17**（两条测试守着）。
- `use_cost_regulated_linear_velocity_scaling=false` 意味着**门口不再自动降速**，
  贴墙/贴门的保护只剩 `front_stop` 和选择器，改速度相关参数时要记得这一点。

## 3.95 ⭐ v1.3 冻结快照（2026-11-03 收工，**用户要求：先不要改动**）

明天开工先读这一节。**除用户明确要求外，下面这些值一个都不要动。**

### 导航（`config/real_nav2.yaml`，实际运行值）
| 参数 | 值 |
| --- | --- |
| `FollowPath.desired_linear_vel` | **0.20** |
| `FollowPath.angular_dist_threshold` | **0.6** |
| `FollowPath.lookahead_dist` / `min` / `max` | **0.60 / 0.40 / 0.85** |
| `use_velocity_scaled_lookahead_dist` | true |
| `inflation_radius`（全局/局部） | **0.48** |
| `footprint_padding` | **0.02** |
| `cost_scaling_factor` | 1.2 |
| `xy_goal_tolerance` | 0.4 |
| velocity_smoother `max_velocity` | **[0.20, 0.0, 1.0]** |
| velocity_smoother `max_accel` | **[0.35, 0.0, 4.0]** |
| BT `RateController` | **0.5 Hz** |

### 底盘
- `base_bridge.wheel_speed_scale` = **0.66**

### 今天修好并冻结的行为
- 安全链：左右扇区不再取同一个值；ω 符号抖动只归零转向、保留前进
- 单点 / 两点 / **多点导航**（多点用 `NavigateThroughPoses`，途经点不停车；
  终点距车 <1 m 的闭环自动改逐段执行）
- 多点预览画出穿过所有途经点的完整折线

### 明天的任务（用户指定）
**解决"靠近门口速度慢"**。已知相关信息：
- `front_slow` 参数（横向 ±0.22、深度 0.30~0.50、`slowdown_ratio 0.8`）
- `approach_velocity_scaling_dist`（默认 0.6，**未显式设置**）
- RPP 的曲率限速（转弯时 0.06~0.15）
- 排查顺序：先看 `/cmd_vel_nav` 在门口的实际数值 vs `/cmd_vel`，确认是哪一层在降速
  （控制器自身 / 平滑器 / collision_monitor 的 slowdown），再动参数。**一次只改一个。**

### ⚠️ 建图调参禁止修改导航共用文件（2026-11-03 血的教训）

`real_nav2.yaml` 和 `real_navigate_to_pose.xml` 是**导航与建图共用**的。
2026-11-03 为了建图效率改了下面这些值，**导航立刻退化**（直线左右摆、门口转不过去）：

| 参数 | 导航（v1.2，正确值） | 建图时曾改成 | 后果 |
| --- | --- | --- | --- |
| `FollowPath.angular_dist_threshold` | **0.6** | 3.1416 | 关掉原地对准 → 门口转不过去 |
| `FollowPath.lookahead_dist` | **0.60** | 0.45 | 前视太短 → 直线左右摆 |
| `FollowPath.min_lookahead_dist` | **0.40** | 0.32 | 同上 |
| `FollowPath.approach_velocity_scaling_dist` | 默认 0.6 | 0.25 | 临近终点减速区变化 |
| BT `RateController` | **0.5 Hz** | 0.25 Hz | 重规划变慢 |

**当前状态**：以上全部已恢复 v1.2（commit `4c5a70c`）。
**规则**：以后建图调参只能在**建图专用**的文件/launch 里做，
或者干脆接受建图慢一点。**不要再动这两个共用文件。**

**自动建图的坑（2026-11-03 全部踩过）**
- **建图必须用 `real_mapping.rviz`**（launch 里已改好）：`real_localization.rviz`
  里的 Map Edit 面板会持续重发旧 `/map`，与 slam 的新地图交替刷屏 → 看着像"地图不长"。
- **`use_room_gate: False`**：房间门控会把走廊当成一个房间，只要它还有前沿就永不
  进别的房间（实测出房间后困在走廊）。关掉用全局前沿。
- **改完 launch 参数必须 `ros2 param get /<node> <param>` 核对**：曾把参数加到
  相邻的 `map_free_around_robot` 上，探索器一直用默认值，优化实际没生效。
- **效率参数（2026-11-03 实测最优）**：`angular_dist_threshold 3.1416`（不平移转向）、
  `approach_velocity_scaling_dist 0.25`、BT `RateController 0.25 Hz`、
  探索器 `replan_s 1.5`、目标超时 15 s。实测前进 45.6% / 静止 7.8% / 地图 +8529(80 s)。
- **不要靠加 inflation/footprint_padding 让过门更居中**：0.50 / 0.05 都会让墙边
  候选落点变成 cost>=99 → 探索器连续拉黑 → 车完全不走（实测）。保持 0.48 / 0.02。
- **脱困有两条触发路径**：一条受 `escape_after_failures`，另一条（连续 3 次不可通行）
  曾经是**硬编码**。脱困 = `_set_manual(True)` = 自动链路被门控清零 = 车彻底停住。
  现在两条都服从同一参数。
- **死胡同判定要数 `cost < 99` 的格子**，不能数 `cost == 0`：膨胀 0.48 让墙边
  代价都 >0，数 0 会把几乎所有前沿误判成死胡同（实测同一目标连续 73 次被拒）。
- **墙脚目标落点搜索半径 1.2 m，且找不到要回退前沿点本身**（不能返回 None）：
  返回 None 会导致"连续拉黑 → 只转不走"。修复后原地转 66% → 3.2%。
- **墙脚目标落点搜索半径 0.8 m**（原 0.4 m）：墙脚附近全被膨胀覆盖，0.4 m 内
  找不到合法落点 → 目标被拉黑 → 连续失败进脱困 → 左右转循环。
- **前沿不能太近**：兜底分支已要求 ≥0.5 m。以前会派 0.2 m 的前沿 → Nav2 认为已到点、
  `/cmd_vel_nav` 恒 0 → 车原地不动、探索器反复派同一点。
- **起步要开阔**：kickstart 在 `front < 0.45 m` 时会反复 blocked/orient，
  走不完就等 30 s 超时；这期间 `manual_enabled=True`，**自动链路全被门控清零**。
- **建图前查雷达**：`ros2 topic hz /scan` 应 ≈10 Hz。残留 `sllidar` 进程会占着
  `/dev/ttyUSB0`，新雷达起不来且**不报错** → ready=False、slam 无输入、TF 外推失败。
  用 `kill -9 <旧 PID>` 清掉。
- **超声不要改成"只在倒车时轮询"**：`rear_guard` 无数据会 fail-safe 报车尾被挡，
  探索器脱困永远失败 → `manual_enabled` 卡 True → 自动链路被门控清零。
- **节点"启动后一行日志都没有"= 大概率没挂上定时器**。已有回归测试
  `test_auto_mapping_nodes_wired` 守住这条。

**安全链两个已修 bug（2026-11-03，别再引入）**
- `directional_safety_selector._sector_min`：`if side>0 / else` 两块代码**曾经完全一样**，
  导致左右永远取同一值、"往空旷一侧转"永不触发。左前 = 150~180°，右前 = -180~-150°。
- `directional_safety_core`：ω 符号与监控回执不符时**整帧归零**会导致直线顿挫。
  现在前进行驶只归零转向、保留前进；纯旋转仍整帧拒绝（有单测守护，别改）。

**⚠️ 局部代价地图不要启用 `range_layer`**：它等不到超声数据时会把代价地图
更新拖住 → 控制器拿不到新鲜地图 → `computeVelocityCommands` 失败 →
`[follow_path] Aborting handle` 每秒一次、`/cmd_vel_nav` 恒 0。
现象是"短目标能到、长目标必卡"。倒车安全由 `rear_guard` 独立保障。

**Map Edit 面板**：橡皮工具已加发布去重 + 4 Hz 限速（原来每帧重发 `/map`，
30 Hz 冲垮 AMCL，是"车完全不动"的总根源）。

## 3.9 血泪教训（2026-11-01，务必遵守）

1. **"规划穿墙"先查数据源，别查算法**
   那天把规划器、代价地图、膨胀、旋转逻辑查了个遍，真凶是 `map_seal` 输出的
   `/map_sealed` 与 `/map` **逐点错位**（151 个墙点 0 个对得上）——
   代价地图里的墙根本不在看到的位置。
   **排查顺序**：`/map` → `/map_sealed` → `/global_costmap/costmap`
   三级**逐点**比对（同一世界坐标上三者的值必须一致），再怀疑算法。

2. **任何"坐标搬运/缩放/裁剪"代码必须逐点校验**
   固定画布、图像缩放、坐标系变换这类代码，**只看尺寸对是不够的**。
   要取真实特征点（墙点）验证落位。写完后立刻 A/B 比对。

3. **RViz 里的线不等于实时数据**
   Path 显示会一直保留最后一次收到的消息。判断"规划对不对"要抓话题
   （`/plan`、`/two_point_preview_path`）的**实时内容**，不是看画面。

4. **改安全/代价参数必须 A/B 回归**
   例：`track_unknown_space: true` 一次就让 3 组路径**全部规划失败**。
   改任何影响规划的参数，先记录"改之前能成功的 3 组起终点"，改完重跑对比。

5. **新增功能不得破坏旧功能**（用户反复强调）
   加新按钮/新逻辑时**复用已验证的函数**（如 `loadAndPublishMap`），
   不要另写一套并行实现。每次改完必须回归：旧路径至少跑一次。

## 3.98 🛡 防"车不动"的两道自检（2026-11-04）

2026-11-04 连续两次因为**低级代码错误**导致"点开始导航但车完全不动"：
新增回调方法没插进文件、新增字段没在 `__init__` 赋值。都补了自动检查。

### ① 静态守护（每次跑测试都会执行）
`test_nodes_attributes_defined.py`：AST 扫描所有节点类，
**读取了从未赋值过的 `self.xxx`** 就报错。这类 bug 运行时表现就是节点崩、车不动。
```bash
source /opt/ros/humble/setup.bash && source ros2_ws/install/setup.bash
PYTHONPATH=ros2_ws/src/fwr_bringup .venv/bin/python -m pytest ros2_ws/src/fwr_bringup/test -q
```

### ② 运行自检（每次启动栈、开导航之前跑）
```bash
bash tools/check_stack.sh /tmp/fwr_runs/<本次日志>.log
```
检查六项：进程存活 / 节点在 ROS 图里 / 三个导航服务在位 /
**冻结参数是否被意外改动** / 雷达频率 / launch 日志有无 `process has died`。
全绿才开导航；不绿会列出具体哪一项。

## 4. 验证矩阵（先跑最小集，最后再全量）

| 改动类型 | 最小验证 |
| --- | --- |
| 纯 Python 核心/协议/几何 | `PYTHONPATH=ros2_ws/src/fwr_bringup .venv/bin/python -m pytest -q ros2_ws/src/fwr_bringup/test/test_<area>.py` |
| 影响多个节点/launch | 先跑对应 test 文件，再 `source /opt/ros/humble/setup.bash && .venv/bin/python -m pytest -q tests ros2_ws/src/fwr_bringup/test` |
| ROS 包/接口/launch | `cd ros2_ws && colcon build --packages-select fwr_interfaces fwr_bringup --symlink-install` |
| launch 语法 | `.venv/bin/python -m py_compile <launch.py>`；必要时 `ros2 launch <pkg> <file> --show-args` |
| ESP32-S3 固件 | 主机测试与 `idf.py build` 见 `firmware/esp32s3_base_control/README.md`；烧录前断开电机 12 V |
| 仿真 | 用隔离 `ROS_DOMAIN_ID` + 独立日志，例：`/tmp/fwr_*.log`；不要占用实机话题 |

测试证据必须写清：**命令 + 结果 + 日志路径**。只跑过测试不算“实机已验证”。

## 5. 安全红线

- **电量低于 21.6 V（单节 3.60 V）不要跑自动导航/长距离**：2026-11-22 08:40
  就是低电整机掉电（`last` 标 crash、无关机序列，掉电前 JSY 表 USB 先消失、后雷达串口超时）。
  低电会把「雷达崩 / 面板 `--` / 安全链卡 inactive」全搅在一起，排查时先看 `journalctl --list-boots`。
- **未经用户在当前会话明确同意，不向实机发运动命令**，不直接 `ros2 topic pub /cmd_vel`，不把 `motion_enabled` 改成 true。
- 不自动 `git commit` / `git push`；需要时先问用户。
- 不把 API key、密码写进仓库或配置文件；使用 `FWR_LLM_API_KEY` 等环境变量。
- 烧录/带电测试：先断电机 12 V、车轮悬空、可随时断电。软件停止 ≠ 硬件急停。
- 测试不依赖真实硬件；硬件结论必须单独标注“已验证 / 未验证”。

## 6. 省 token / 防重复（硬规则）

- **一个事实只写一处**：长期规则写本文件；会话结果写 `AGENT_LOG.md`；计划进度写 `progress.md`。不要三处复制。
- **改动即文档（用户 2026-11-21 明确要求）**：每次改完代码/参数/硬件，**当场**同步文档，不要攒到收尾。
  长期有效的事实（硬件、接口、冻结值、已验证行为）→ 本文件；当天的过程与证据 → `docs/AGENT_LOG.md`。
- **先搜后做**：动手前用 `grep` 搜代码、日志和计划，确认没做过；不要凭印象重跑一遍排查。
- **输出要小**：`head` / `tail`、`--once`、`-l`、`wc -l`、`timeout`；大输出先落盘再 `grep`，不要把整个日志贴进上下文。
- **独立调用并行**：一个消息里批量发互不依赖的读取/搜索；大范围探索交给 subagent，只让它回传 ≤20 行结论。
- **不在会话中途重写本文件**：会改变提示前缀、降低 KV 缓存命中；要么开工前改，要么收尾时改。
- **阶段边界压缩**：长任务在完成一个阶段后用 `/compact` 或开新会话；不要把整段历史拖到上下文腐烂。
- **最小验证**：改什么跑什么；全量测试只在交接前跑一次，不反复刷。
- **失败也记**：试过但没用的方案写进日志，避免下个会话再踩。

## 7. 会话收尾（必须）

在 `docs/AGENT_LOG.md` 末尾追加一条（只追加、不删除历史，时间用 Asia/Shanghai）：

```markdown
## YYYY-MM-DD HH:MM · 一句话标题

### 会话目标
### 仓库改动（文件 / 新增 / 修改 / 删除）
### 仓库外改动（环境变量、系统配置、设备）
### 已验证（命令 + 结果 + 日志路径）
### 未验证 / 遗留问题
### 当前运行状态（进程、PID、端口）
### 下一步
```

同时更新对应 `progress.md`；只有**长期有效的事实**才回写本文件。下一位接手者应先读最后 2–3 条日志，不要假设“上次说的”已经落地。

更细的按需流程见项目 skill：`.agents/skills/fwr-workflow/SKILL.md`。
调研依据与插件清单见 `docs/agent/token-efficient-workflow.md`。
