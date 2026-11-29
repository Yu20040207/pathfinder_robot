"""控制链路（WiFi / 4G / 蓝牙）回归 —— 2026-11-29 用户要求的新按钮。

用户原话：「手动模式下添加蓝牙控制功能，添加一个按键在手动授权的右边，
名字叫做控制链路，点开之后有 wifi，4G，蓝牙三个选项」。

这个功能最容易坏的地方（都钉在这里）：
1. 云端 `/ws/control` 是**字段白名单**，漏加 `link` → 手机点了车端永远收不到；
2. 4G 的 RNDIS 网口 `enx*` 会让"实际链路"错报成 WiFi（11-25 踩过）；
3. 蓝牙 UUID 必须车端/页面**完全一致**，写错一个字符就连不上；
4. iOS Safari 没有 Web Bluetooth → 蓝牙选项必须置灰，不能静默失效。
"""

from __future__ import annotations

import re
from pathlib import Path

import pytest

from fwr_bringup.link_utils import (LINK_LABELS, LINKS,
                                    default_link_from_route_table,
                                    normalize_link, parse_ble_payload)

ROOT = Path(__file__).resolve().parents[1]
PAGE = ROOT / 'cloud/web/car.html'
BLE_NODE = ROOT / 'ros2_ws/src/fwr_bringup/fwr_bringup/ble_ctrl_bridge.py'
CLOUD = ROOT / 'cloud/api/app.py'
UNIT = ROOT / 'deploy/systemd/fwr-ble.service'
SETUP = ROOT / 'ros2_ws/src/fwr_bringup/setup.py'


def page() -> str:
    return PAGE.read_text(encoding='utf-8')


# ---------------------------------------------------------------- 纯逻辑
ROUTE_WIFI = """Iface\tDestination\tGateway \tFlags\tRefCnt\tUse\tMetric\tMask\t\tMTU\tWindow\tIRTT
wlo1\t00000000\t0101A8C0\t0003\t0\t0\t600\t00000000\t0\t0\t0
wlo1\t0001A8C0\t00000000\t0001\t0\t0\t600\t00FFFFFF\t0\t0\t0
"""

ROUTE_PPP = """Iface\tDestination\tGateway \tFlags\tRefCnt\tUse\tMetric\tMask\t\tMTU\tWindow\tIRTT
ppp0\t00000000\t0164400A\t0003\t0\t0\t700\t00000000\t0\t0\t0
wlo1\t0001A8C0\t00000000\t0001\t0\t0\t600\t00FFFFFF\t0\t0\t0
"""

ROUTE_RNDIS_ONLY = """Iface\tDestination\tGateway \tFlags\tRefCnt\tUse\tMetric\tMask\t\tMTU\tWindow\tIRTT
enx020c29a39b6d\t00000000\t0101A8C3\t0003\t0\t0\t20100\t00000000\t0\t0\t0
"""


def test_route_table_wifi():
    assert default_link_from_route_table(ROUTE_WIFI) == 'wifi'


def test_route_table_ppp_is_4g():
    assert default_link_from_route_table(ROUTE_PPP) == '4g'


def test_rndis_port_never_counts_as_a_link():
    """EC200A 的 RNDIS 网口不通外网：只能报"未知"，绝不能报 wifi。"""
    assert default_link_from_route_table(ROUTE_RNDIS_ONLY) == ''


def test_route_table_garbage_is_unknown():
    assert default_link_from_route_table('') == ''
    assert default_link_from_route_table('总計 0\n') == ''
    assert default_link_from_route_table(ROUTE_WIFI.splitlines()[0]) == ''


def test_route_table_wifi_then_ppp_keeps_ppp():
    text = ROUTE_WIFI + 'ppp0\t00000000\t0164400A\t0003\t0\t0\t700\t00000000\t0\t0\t0\n'
    assert default_link_from_route_table(text) == '4g'


@pytest.mark.parametrize('raw,want', [
    ('wifi', 'wifi'), ('WiFi', 'wifi'), ('WLAN', 'wifi'),
    ('4g', '4g'), ('4G', '4g'), ('cellular', '4g'),
    ('ble', 'ble'), ('BT', 'ble'), ('bluetooth', 'ble'),
    ('', None), (None, None), ('lora', None), ('  ', None),
])
def test_normalize_link(raw, want):
    assert normalize_link(raw) == want


def test_links_and_labels_agree():
    assert set(LINKS) == set(LINK_LABELS) == {'wifi', '4g', 'ble'}


@pytest.mark.parametrize('raw,want', [
    (b'{"linear":0.2,"angular":0.0,"ttl_ms":800}', {'linear': 0.2}),
    ('{"type":"nav","action":"manual"}', {'type': 'nav'}),
    (b'  {"linear":0,"ttl_ms":0}  ', {'linear': 0}),
])
def test_parse_ble_payload_ok(raw, want):
    body = parse_ble_payload(raw)
    assert body is not None
    for key, value in want.items():
        assert body[key] == value


@pytest.mark.parametrize('raw', [b'', b'not json', b'[1,2]', b'\xff\xfe', b'"str"'])
def test_parse_ble_payload_rejects(raw):
    assert parse_ble_payload(raw) is None


# ---------------------------------------------------------------- 页面
def test_link_card_sits_right_of_manual_arm():
    html = page()
    i_arm = html.index('id="armCard"')
    i_link = html.index('id="linkCard"')
    assert i_link > i_arm, '控制链路必须在手动授权右边（DOM 顺序）'
    assert '控制链路' in html[i_link - 200:i_link + 200]
    # 状态行要能放下 5 格，否则第 5 格会掉到下一行
    assert 'grid-template-columns: repeat(5, 1fr)' in html


def test_picker_has_three_options():
    html = page()
    picker = html[html.index('id="linkPicker"'):html.index('<main id="mainContent">')]
    for link, label in (('wifi', 'WiFi'), ('4g', '4G'), ('ble', '蓝牙')):
        assert f'data-link="{link}"' in picker
        assert label in picker
    assert 'id="linkPickerClose"' in picker


def test_ble_device_search_escalates_filters():
    """2026-11-29 现场：真实 Chrome 里设备框弹出来了，但列表里**没有 fwr-n305-ctl**。
    只按名字/服务筛选都可能搜不到，必须逐级放宽到"列出附近全部设备"，
    否则用户永远看不到车端。"""
    html = page()
    assert 'async function bleRequestDevice()' in html
    assert 'services: [BLE_SERVICE]' in html        # ① 服务 UUID 筛选
    assert "namePrefix: 'fwr-'" in html             # ② 名字筛选
    assert 'acceptAllDevices: true' in html         # ③ 全量兜底
    assert 'optionalServices: [BLE_SERVICE]' in html
    # 只在"秒回没搜到"时降级，用户主动取消不许连环弹框
    assert 'quick' in html and '< 2000' in html


def test_ble_node_guards_advertising_instance():
    """2026-11-29 实机：手机断开后 BlueZ 再开广播失败（0x2039 -38），
    ActiveInstances 归 0 → 车彻底搜不到。节点必须自己巡检并重新注册。"""
    src = (ROOT / 'ros2_ws/src/fwr_bringup/fwr_bringup/ble_ctrl_bridge.py').read_text(encoding='utf-8')
    assert 'ActiveInstances' in src
    assert 'GLib.timeout_add_seconds(5, _guard_adv)' in src
    assert 'RegisterAdvertisement(adv.PATH, {})' in src
    assert 'UnregisterAdvertisement(adv.PATH)' in src


def test_ble_node_registers_just_works_agent():
    """2026-11-29 实机根因：连上约 30 s 被 BlueZ 用 0x05(Authentication Failure) 断开。

    btmon 实证：手机用需要加密的 L2CAP(EATT) → 车端发 SMP Security Request →
    **车端没有配对代理，配对没人处理 → SMP 事务 30 s 超时 → 主动断开**。
    必须注册 NoInputNoOutput 的 Just Works 代理并设为默认。
    """
    src = (ROOT / 'ros2_ws/src/fwr_bringup/fwr_bringup/ble_ctrl_bridge.py').read_text(encoding='utf-8')
    assert 'PairingAgent' in src
    assert 'RegisterAgent(agent.PATH' in src
    assert "'NoInputNoOutput'" in src
    assert 'RequestDefaultAgent' in src
    assert 'RequestAuthorization' in src and 'RequestConfirmation' in src


def test_ble_connected_shows_check_and_cancel_button_styled():
    """2026-11-29 用户要求：连上蓝牙后卡片显示「蓝牙 ✓」；控制链路的「取消」
    要和其它按钮同一套风格（原来是浏览器默认灰按钮）。"""
    html = page()
    assert "'蓝牙 ✓'" in html                     # 连上打勾
    assert "'蓝牙⟳'" in html and "'蓝牙✗'" in html  # 重连中/失败仍然区分
    assert '#mapPickerClose, #linkPickerClose' in html   # 两处取消共用样式
    assert 'width: 100%; padding: 12px 6px; border-radius: 10px' in html


def test_ble_check_mark_requires_live_link():
    """✓ 不能只看句柄：2026-11-29 车端服务重启后内核里旧连接还在，
    页面会以为连着（假状态）。用 TX 心跳（车端 500 ms 一帧）判定存活。"""
    html = page()
    assert 'function bleAlive()' in html
    assert 'bleLastRx' in html
    assert '< 3000' in html                 # 3 s 没心跳就算死链路
    assert '蓝牙心跳中断' in html            # 兜底重连
    assert "text = '蓝牙 ✓'" in html


def test_ble_works_when_cloud_is_down():
    """2026-11-29 用户问：平板没网了还能用蓝牙手动控制吗？

    车端没问题（`_on_mqtt_disconnect` 只清 `_cmd`，**不关** motion/manual 门；
    手动授权走 BLE 也是同一个 `_handle_nav`）。挡住的是**页面自己**：
    `offlineTick()` 会在断网约 45 s 后弹 `#shutdownView` 全屏「设备离线」，
    把摇杆盖住。所以：
      ① 蓝牙活着时不平铺离线页；
      ② 断网时 `robotState.manual` 是旧值，不能拿它当"已授权"直接 return。
    """
    html = page()
    assert 'if (ctrlLink === \'ble\' && bleAlive()) {\n    robotOfflineSince = 0;' in html
    assert 'const stateFresh = lastStateAt && (Date.now() - lastStateAt) < 5000;' in html
    assert 'if (stateFresh && robotState.manual) return true;' in html


def test_ble_auto_reconnects_after_drop():
    """2026-11-29 实机：蓝牙链路只撑了 32 s（车端 15:00:15 连上、15:00:48 断开），
    页面一断就回落云控制 → 用户体感"蓝牙自己没了"。必须自动重连。"""
    html = page()
    assert 'function bleScheduleReconnect()' in html
    assert 'bleGattUp' in html                      # 首次连接与重连共用同一段
    assert "bleRetryLeft = 6" in html                # 最多 6 次
    assert 'bleScheduleReconnect();' in html         # 断线事件里真的调用了
    assert '蓝牙⟳' in html                            # 卡片上要能看到"重连中"
    assert 'clearTimeout(bleRetryTimer)' in html     # 主动断开要能取消重连


def test_ble_detects_shell_browsers_like_quark():
    """2026-11-29 现场：用户用**夸克**，UA 带 `Chrome/144` → 自检误报成 Chrome，
    而它的网页蓝牙实际不可用（requestDevice 立刻 NotFoundError 又被静默吞掉
    → 用户看到"点了没反应"）。必须：识别厂商壳、页面直说、给一键跳 Chrome 的入口。"""
    html = page()
    # 厂商识别表要覆盖夸克/UC/微信等国产壳
    for token in ('Quark', 'UCBrowser', 'MicroMessenger', 'baiduboxapp', 'HuaweiBrowser'):
        assert token in html
    assert 'function bleBrowserName()' in html
    assert 'BLE_REAL_CHROME' in html
    assert '非Chrome本体' in html
    # 明确提示 + 一键用 Chrome 打开（intent:// 只做按钮，不自动跳）
    assert 'id="linkBrowserWarn"' in html
    assert 'id="linkOpenChrome"' in html and "intent://" in html
    assert "package=com.android.chrome" in html
    # NotFoundError 不许再静默
    assert "nm === 'NotFoundError'" in html
    assert '没搜到设备' in html


def test_ble_option_clickable_but_marks_unavailable():
    """2026-11-29 现场：蓝牙项用 `disabled` → 点了**完全没反应**，用户以为坏了。
    现在必须：灰色但可点，点了明确说原因；并且弹层里有一行环境自检。"""
    html = page()
    assert 'navigator.bluetooth' in html
    assert '/iPad|iPhone|iPod/' in html
    assert '不支持网页蓝牙' in html
    # 不许再靠 disabled 静默吞掉点击
    assert 'bleOpt.disabled = true' not in html
    assert "bleOpt.classList.add('dis')" in html
    assert 'aria-disabled' in html
    # 点了要有提示，且不关弹层
    assert 'if (!BLE_OK) {' in html and 'showToast(BLE_HELP[BLE_WHY]' in html
    # 环境自检行（HTTPS / 蓝牙API / 浏览器）
    assert 'function bleDiag()' in html and "id=\"linkDiag\"" in html
    assert "'HTTPS✔'" in html and "'蓝牙API✔'" in html


def test_page_sends_link_preference():
    html = page()
    assert "action: 'link'" in html
    assert "localStorage.setItem('fwr_ctrl_link'" in html


def test_ble_uuids_match_car_side():
    """页面与车端 UUID 必须逐字符一致，否则 Web Bluetooth 连不上。"""
    html = page()
    node = BLE_NODE.read_text(encoding='utf-8')
    for name in ('SERVICE', 'RX', 'TX'):
        m_page = re.search(rf"BLE_{name} = '([0-9a-f-]+)'", html)
        m_node = re.search(rf"{name}_UUID = '([0-9a-f-]+)'", node)
        assert m_page and m_node, f'{name} UUID 没找到'
        assert m_page.group(1) == m_node.group(1), f'{name} UUID 不一致'


def test_ble_unavailable_reason_is_diagnosed():
    """2026-11-29 现场：安卓平板也说"不支持蓝牙"。真因是页面走 HTTP ——
    Web Bluetooth 是 [SecureContext] API，HTTP 页面上 `navigator.bluetooth` 根本不存在。
    页面必须区分 iOS / HTTP / 其他浏览器三种情况，不能笼统说"设备不支持"。"""
    html = page()
    assert 'window.isSecureContext' in html
    assert "BLE_WHY" in html and "'insecure'" in html
    assert 'BLE_HELP' in html
    # 必须给出 Android Chrome 白名单的具体入口
    assert 'unsafely-treat-insecure-origin-as-secure' in html
    # 也给出 HTTPS 备选（443 上的自签/域名证书，点继续前往即可）
    assert 'https://8.163.69.109:8443/car/' in html or 'https://8.163.69.109/car/' in html
    # 多行说明要能显示换行
    assert '#linkPickerNote { white-space: pre-line' in html


def test_page_ble_write_uses_ttl():
    """蓝牙指令必须带 ttl_ms：车端 parse_command 靠它查过期，不带就是默认 800 ms —— 显式给。"""
    html = page()
    assert 'bleJson({linear, angular, ttl_ms: 800})' in html
    assert 'bleJson({linear: 0, angular: 0, ttl_ms: 0})' in html


# ---------------------------------------------------------------- 云端 / 车端接线
def test_cloud_forwards_link_field():
    text = CLOUD.read_text(encoding='utf-8')
    assert "if raw.get('link'):" in text
    assert "body['link'] = str(raw['link'])" in text


def test_car_node_dispatches_link_action():
    text = (ROOT / 'ros2_ws/src/fwr_bringup/fwr_bringup/mqtt_bridge.py').read_text(encoding='utf-8')
    assert "if action == 'link':" in text
    assert "'/ble/in'" in text and "'/ble/state'" in text
    assert "body['link_pref']" in text and "body['link_actual']" in text


def test_ble_service_unit_is_root_and_tied_to_base():
    unit = UNIT.read_text(encoding='utf-8')
    assert 'User=root' in unit, 'BlueZ GATT 注册只有 root 能过 polkit'
    assert 'PartOf=fwr-base.service' in unit
    assert 'ble_ctrl_bridge' in unit


def test_entry_point_registered():
    assert 'ble_ctrl_bridge = fwr_bringup.ble_ctrl_bridge:main' in SETUP.read_text(encoding='utf-8')
