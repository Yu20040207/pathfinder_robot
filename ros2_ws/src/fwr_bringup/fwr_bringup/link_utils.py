"""控制链路（WiFi / 4G / 蓝牙）的纯逻辑，2026-11-29。

拆出来是为了能在没有 rclpy 的开发机 venv 里跑单测
（`mqtt_bridge` / `ble_ctrl_bridge` 都要 import rclpy，venv 里没有）。

三件事：
1. `default_link_from_route_table()`：读 `/proc/net/route` 文本判断"实际在用哪条"；
2. `normalize_link()`：手机发来的链路名归一化（只认 wifi / 4g / ble）；
3. `parse_ble_payload()`：蓝牙写进来的字节 → dict（和 MQTT 同一套字段）。

⚠️ 4G 的数据通道是 **ppp0**；EC200A 的 RNDIS 网口 `enx*` **不通外网**，
判断时必须排除，否则 WiFi 一断就会把实际链路错报成 WiFi（2026-11-25 踩过）。
"""

from __future__ import annotations

import json
from typing import Any, Optional

LINKS = ('wifi', '4g', 'ble')

#: 手机端显示名（页面 `linkLabel()` 必须一致）
LINK_LABELS = {'wifi': 'WiFi', '4g': '4G', 'ble': '蓝牙'}


def normalize_link(value: Any) -> Optional[str]:
    """把任意输入归一成 wifi / 4g / ble；不认识返回 None。"""
    text = str(value or '').strip().lower()
    if text in ('wifi', 'wi-fi', 'wlan', 'lan', 'ethernet'):
        return 'wifi'
    if text in ('4g', 'lte', 'ppp', 'cellular', 'mobile'):
        return '4g'
    if text in ('ble', 'bluetooth', 'bt'):
        return 'ble'
    return None


def default_link_from_route_table(text: str) -> str:
    """从 `/proc/net/route` 内容判断默认路由走哪种链路：`'4g'` / `'wifi'` / `''`。

    `/proc/net/route` 每行：Iface Destination Gateway Flags RefCnt Use Metric Mask
    默认路由 = Destination `00000000`，且 Flags 里 `RTF_UP`(0x1) 置位。
    """
    wifi = ''
    for line in text.splitlines()[1:]:
        cols = line.split()
        if len(cols) < 8:
            continue
        iface, dest, flags = cols[0], cols[1], cols[3]
        try:
            if dest != '00000000' or not (int(flags, 16) & 0x1):
                continue
        except ValueError:
            continue
        if iface.startswith('ppp'):
            return '4g'
        if iface.startswith('enx'):
            # EC200A 的 RNDIS 网口（192.168.43.x），不通外网，不能算链路
            continue
        if iface.startswith(('wl', 'eth', 'en')):
            wifi = 'wifi'
    return wifi


def parse_ble_payload(raw: bytes | str) -> Optional[dict]:
    """蓝牙 GATT 写入的报文 → dict。非法（非 UTF-8 / 非 JSON / 非对象）返回 None。"""
    try:
        text = raw.decode('utf-8') if isinstance(raw, (bytes, bytearray)) else str(raw)
    except UnicodeDecodeError:
        return None
    text = text.strip()
    if not text:
        return None
    try:
        body = json.loads(text)
    except ValueError:
        return None
    if not isinstance(body, dict):
        return None
    return body
