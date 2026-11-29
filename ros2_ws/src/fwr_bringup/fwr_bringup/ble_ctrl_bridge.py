#!/usr/bin/env python3
"""蓝牙手动控制通道（2026-11-29）—— 车端 BLE GATT 外设。

手机页面「控制链路 → 蓝牙」用 **Web Bluetooth** 直连本节点（仅 Android Chrome；
iOS Safari 不支持 Web Bluetooth，页面那边会置灰）。

设计原则：**本节点只做搬运，不做控制逻辑**。
写进来的 JSON 原样丢到 `/ble/in`，由 `mqtt_bridge` 用与 MQTT **完全相同**的一套
解析（`parse_command` 的 max_v/max_w 钳位、ttl、`motion_enabled`/`manual_enabled`
双门控）处理 —— 蓝牙通道没有任何绕过安全链的新路径。

UUID（页面里必须一致）：
    SERVICE 6f776572-626c-6500-8000-00805f9b34fb
    RX 订阅? 否；RX = 手机写  → 6f776572-626c-6501-8000-00805f9b34fb
    TX = 车端通知（notify）  → 6f776572-626c-6502-8000-00805f9b34fb

报文（UTF-8 JSON，与 MQTT 字段一致）：
    {"linear":0.20,"angular":0.0,"ttl_ms":800}   摇杆（推荐 12~20 Hz，ttl 必须给）
    {"type":"nav","action":"manual"}             手动授权（等价页面点「手动授权」）
    {"linear":0.0,"angular":0.0,"ttl_ms":0}      急停

依赖（Ubuntu 22.04 自带，**不要 pip 安装**）：`python3-dbus`、`python3-gi`、BlueZ ≥ 5.48。

⚠️ 必须用 **system python3** 跑（`python3 -c "import dbus, gi"` 通过），
项目 venv 里没有 `gi`/`dbus` 的绑定。

⚠️ 权限：注册 GATT 应用需要 root（BlueZ 的 polkit 只放行 root）。
"""

from __future__ import annotations

import json
import sys
import threading
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

from fwr_bringup.link_utils import parse_ble_payload

SERVICE_UUID = '6f776572-626c-6500-8000-00805f9b34fb'
RX_UUID = '6f776572-626c-6501-8000-00805f9b34fb'
TX_UUID = '6f776572-626c-6502-8000-00805f9b34fb'
ADV_NAME = 'fwr-n305-ctl'
APP_PATH = '/org/fwr/ble'
BLUEZ = 'org.bluez'
PROPS = 'org.freedesktop.DBus.Properties'


def _dbus():
    """延迟导入，方便在没有 D-Bus/gi 的开发机上做纯逻辑单测。"""
    import dbus
    import dbus.mainloop.glib
    import dbus.service
    from gi.repository import GLib
    return dbus, dbus.service, GLib


class BleBridge(Node):
    def __init__(self) -> None:
        super().__init__('ble_ctrl_bridge')
        self.declare_parameter('adapter', 'hci0')
        self.declare_parameter('name', ADV_NAME)
        self.publisher = self.create_publisher(String, '/ble/in', 10)
        self._state_pub = self.create_publisher(String, '/ble/state', 10)
        self.adapter = str(self.get_parameter('adapter').value)
        self.adv_name = str(self.get_parameter('name').value)
        # ⚠️ 不能叫 `clients`：rclpy 的 Node 已有只读属性 `clients`（服务客户端列表），
        # 赋值会抛 `AttributeError: can't set attribute 'clients'`（2026-11-29 实机踩到）。
        self.ble_clients = 0      # 已开始 notify 的客户端数（≈ 已连接手机数）
        self.ble_ready = False    # GATT 应用 + 广播都注册成功
        self.last_write = 0.0
        self.create_timer(1.0, self._publish_state)
        self.get_logger().info('ble_ctrl_bridge 启动（等待 GATT 注册）')

    # ---- ROS 出口 ----
    def accept(self, raw: bytes) -> bool:
        """把 GATT 写入转成 `/ble/in` 上的 JSON 字符串。返回是否被接受。"""
        body = parse_ble_payload(raw)
        if body is None:
            self.get_logger().warn('蓝牙写入不是合法 JSON 对象，已丢弃',
                                   throttle_duration_sec=5.0)
            return False
        self.last_write = time.monotonic()
        self.publisher.publish(String(data=json.dumps(body, separators=(',', ':'))))
        return True

    def _publish_state(self) -> None:
        body = {'ready': bool(self.ble_ready), 'clients': int(self.ble_clients),
                'adv': bool(self.ble_ready), 'name': self.adv_name,
                'ts': round(time.time(), 3)}
        self._state_pub.publish(String(data=json.dumps(body, separators=(',', ':'))))


def make_gatt(bridge: BleBridge):
    """构造 BlueZ GATT 应用对象（返回 (app, service, rx, tx, adv)）。"""
    dbus, dbus_service, _GLib = _dbus()

    class PairingAgent(dbus_service.Object):
        """Just Works 配对代理（2026-11-29 实机必需）。

        Android 侧 GATT 用「加密的 L2CAP 通道」（EATT / 信用流控）时，未加密的链路
        会被回 `Insufficient Encryption`，于是 BlueZ 主动发 SMP Security Request 想配对。
        **车端原来没有任何成对代理（agent）**，配对请求没人处理 →
        SMP 事务 **30 秒**超时 → BlueZ 主动断开，原因码 **0x05 Authentication Failure**。
        实机表现就是「连上大约 30 秒后自己断」。
        这里注册能力 `NoInputNoOutput`（Just Works）：所有确认一律同意，不需要人点。
        """

        PATH = f'{APP_PATH}/agent'

        @dbus_service.method(f'{BLUEZ}.Agent1', in_signature='', out_signature='')
        def Release(self):
            pass

        @dbus_service.method(f'{BLUEZ}.Agent1', in_signature='o', out_signature='')
        def RequestAuthorization(self, device):
            bridge.get_logger().info('配对请求（授权）：自动同意')

        @dbus_service.method(f'{BLUEZ}.Agent1', in_signature='ou', out_signature='')
        def AuthorizeService(self, device, uuid):
            pass

        @dbus_service.method(f'{BLUEZ}.Agent1', in_signature='os', out_signature='')
        def RequestConfirmation(self, device, passkey):
            bridge.get_logger().info('配对请求（确认）：自动同意')

        @dbus_service.method(f'{BLUEZ}.Agent1', in_signature='o', out_signature='s')
        def RequestPinCode(self, device):
            return '0000'

        @dbus_service.method(f'{BLUEZ}.Agent1', in_signature='o', out_signature='u')
        def RequestPasskey(self, device):
            return dbus.UInt32(0)

        @dbus_service.method(f'{BLUEZ}.Agent1', in_signature='ous', out_signature='')
        def DisplayPasskey(self, device, passkey, entered):
            pass

        @dbus_service.method(f'{BLUEZ}.Agent1', in_signature='os', out_signature='')
        def DisplayPinCode(self, device, pincode):
            pass

        @dbus_service.method(f'{BLUEZ}.Agent1', in_signature='o', out_signature='')
        def Cancel(self, device):
            pass

    class GattApplication(dbus_service.Object):
        """根对象：BlueZ 通过 GetManagedObjects 发现服务与特征。"""

        def __init__(self, bus, path):
            super().__init__(bus, path)
            self.children = {}

        def add_child(self, path, obj):
            self.children[path] = obj

        @dbus_service.method(f'{dbus.BUS_DAEMON_IFACE}.ObjectManager',
                             in_signature='', out_signature='a{oa{sa{sv}}}',
                             path='/', rel_path=True)
        def GetManagedObjects(self):
            out = {}
            for path, obj in self.children.items():
                out[dbus.ObjectPath(path)] = obj.managed_properties()
            return out

    class PropsMixin:
        """BlueZ 运行期会用 Properties.Get/GetAll 读特征属性。"""

        def managed_properties(self):
            raise NotImplementedError

        @dbus_service.method(PROPS, in_signature='ss', out_signature='v')
        def Get(self, interface, prop):
            return self.managed_properties()[interface][prop]

        @dbus_service.method(PROPS, in_signature='s', out_signature='a{sv}')
        def GetAll(self, interface):
            return self.managed_properties().get(interface, {})

    class GattService(PropsMixin, dbus_service.Object):
        def __init__(self, bus, path, uuid):
            super().__init__(bus, path)
            self.uuid = uuid
            self.children = []

        def managed_properties(self):
            return {
                f'{BLUEZ}.GattService1': {
                    'UUID': dbus.String(self.uuid),
                    'Primary': dbus.Boolean(True),
                    'Characteristics': dbus.Array(
                        [dbus.ObjectPath(p) for p in self.children],
                        signature='o'),
                }
            }

    class GattCharacteristic(PropsMixin, dbus_service.Object):
        def __init__(self, bus, path, uuid, service_path, flags):
            super().__init__(bus, path)
            self.uuid = uuid
            self.service_path = service_path
            self.flags = flags
            self.value = dbus.Array([], signature='y')
            self.notifying = False

        def managed_properties(self):
            return {
                f'{BLUEZ}.GattCharacteristic1': {
                    'UUID': dbus.String(self.uuid),
                    'Service': dbus.ObjectPath(self.service_path),
                    'Flags': dbus.Array(self.flags, signature='s'),
                    'Value': self.value,
                }
            }

        @dbus_service.method(f'{BLUEZ}.GattCharacteristic1',
                             in_signature='a{sv}', out_signature='ay')
        def ReadValue(self, options):
            return self.value

        @dbus_service.method(f'{BLUEZ}.GattCharacteristic1',
                             in_signature='aya{sv}', out_signature='')
        def WriteValue(self, value, options):
            data = bytes(bytearray(value))
            bridge.accept(data)
            self.value = dbus.Array([dbus.Byte(b) for b in data], signature='y')
            self.emit_changed({'Value': self.value})

        @dbus_service.method(f'{BLUEZ}.GattCharacteristic1',
                             in_signature='', out_signature='')
        def StartNotify(self):
            if not self.notifying:
                self.notifying = True
                bridge.ble_clients += 1
                bridge.get_logger().info(f'蓝牙客户端开始订阅（共 {bridge.ble_clients}）')
            self.emit_changed({'Notifying': dbus.Boolean(True)})

        @dbus_service.method(f'{BLUEZ}.GattCharacteristic1',
                             in_signature='', out_signature='')
        def StopNotify(self):
            if self.notifying:
                self.notifying = False
                bridge.ble_clients = max(0, bridge.ble_clients - 1)
                bridge.get_logger().info(f'蓝牙客户端断开（剩 {bridge.ble_clients}）')
            self.emit_changed({'Notifying': dbus.Boolean(False)})

        @dbus_service.signal(PROPS, signature='sa{sv}as')
        def PropertiesChanged(self, interface, changed, invalidated):
            pass

        def emit_changed(self, changed):
            try:
                self.PropertiesChanged(f'{BLUEZ}.GattCharacteristic1', changed, [])
            except Exception:                 # noqa: BLE001
                pass

        def notify(self, text: str):
            """把状态推给已订阅的手机（TX 特征的 notify）。"""
            if not self.notifying:
                return
            self.value = dbus.Array([dbus.Byte(b) for b in text.encode('utf-8')],
                                    signature='y')
            self.emit_changed({'Value': self.value})

    class Advertisement(dbus_service.Object):
        PATH = f'{APP_PATH}/advertisement'

        @dbus_service.method(f'{BLUEZ}.LEAdvertisement1',
                             in_signature='', out_signature='')
        def Release(self):
            bridge.get_logger().warn('广播被 BlueZ 释放')

        def managed_properties(self):
            return {
                f'{BLUEZ}.LEAdvertisement1': {
                    'Type': dbus.String('peripheral'),
                    'ServiceUUIDs': dbus.Array([SERVICE_UUID], signature='s'),
                    'LocalName': dbus.String(bridge.adv_name),
                    'Includes': dbus.Array(['tx-power'], signature='s'),
                }
            }

        @dbus_service.method(PROPS, in_signature='ss', out_signature='v')
        def Get(self, interface, prop):
            return self.managed_properties()[interface][prop]

        @dbus_service.method(PROPS, in_signature='s', out_signature='a{sv}')
        def GetAll(self, interface):
            return self.managed_properties().get(interface, {})

    bus = dbus.SystemBus()
    app = GattApplication(bus, APP_PATH)
    svc_path = f'{APP_PATH}/service0'
    svc = GattService(bus, svc_path, SERVICE_UUID)
    rx_path = f'{svc_path}/rx0'
    tx_path = f'{svc_path}/tx0'
    rx = GattCharacteristic(bus, rx_path, RX_UUID, svc_path, ['write', 'write-without-response'])
    tx = GattCharacteristic(bus, tx_path, TX_UUID, svc_path, ['notify', 'read'])
    svc.children = [rx_path, tx_path]
    app.add_child(svc_path, svc)
    app.add_child(rx_path, rx)
    app.add_child(tx_path, tx)
    adv = Advertisement(bus, Advertisement.PATH)
    agent = PairingAgent(bus, PairingAgent.PATH)
    return app, svc, rx, tx, adv, bus, agent


def register(app, adv, bus, adapter: str, bridge: BleBridge, agent=None) -> None:
    """向 BlueZ 注册 GATT 应用 + 广播（失败只记日志，不崩进程）。"""
    dbus, _svc, _GLib = _dbus()
    adp = bus.get_object(BLUEZ, f'/org/bluez/{adapter}')

    def _ok(what):
        bridge.get_logger().info(f'{what} 注册成功')

    def _err(what):
        def handler(e):
            bridge.get_logger().error(f'{what} 注册失败: {e}')
        return handler

    gatt = dbus.Interface(adp, f'{BLUEZ}.GattManager1')
    gatt.RegisterApplication(APP_PATH, {},
                             reply_handler=lambda: _ok('GATT 应用'),
                             error_handler=_err('GATT 应用'))
    # 配对代理：没有它，SMP 配对永远走不完 → 30 s 后 BlueZ 用 0x05 断开手机
    try:
        agmgr = dbus.Interface(bus.get_object(BLUEZ, '/org/bluez'),
                               f'{BLUEZ}.AgentManager1')
        agmgr.RegisterAgent(agent.PATH, 'NoInputNoOutput')
        agmgr.RequestDefaultAgent(agent.PATH)
        bridge.get_logger().info('配对代理（NoInputNoOutput）注册成功')
    except Exception as e:                # noqa: BLE001
        bridge.get_logger().warn(f'配对代理注册失败（手机可能每 30 s 掉一次）：{e}')

    leadv = dbus.Interface(adp, f'{BLUEZ}.LEAdvertisingManager1')
    leadv.RegisterAdvertisement(adv.PATH, {},
                                reply_handler=lambda: _ok('LE 广播'),
                                error_handler=_err('LE 广播'))
    bridge.ble_ready = True


def main() -> int:
    dbus_mod, _svc, GLib = _dbus()
    dbus_mod.mainloop.glib.DBusGMainLoop(set_as_default=True)
    rclpy.init()
    bridge = BleBridge()
    try:
        app, _svc_obj, _rx, tx, adv, bus, agent = make_gatt(bridge)
        register(app, adv, bus, bridge.adapter, bridge, agent)

        # rclpy 在自己线程里跑，GLib 主循环留主线程（BlueZ 的回调都走 GLib）
        spin = threading.Thread(target=rclpy.spin, args=(bridge,), daemon=True)
        spin.start()

        def _push_state():
            if bridge.ble_ready:
                try:
                    state = {'mode': 'manual', 'clients': bridge.ble_clients}
                    tx.notify(json.dumps(state, separators=(',', ':')))
                except Exception:            # noqa: BLE001
                    pass
            return True                  # True = 继续定时

        GLib.timeout_add(500, _push_state)

        # ⚠️ 2026-11-29 实机踩到：手机断开后，BlueZ 想重新打开广播时
        # `LE Set Extended Advertising Enable (0x2039)` 报 `-38`，广播从此一直是"关"的
        # （`ActiveInstances` 变 0），手机**再也搜不到 fwr-n305-ctl**，页面设备框空白。
        # 重启 fwr-ble 才能恢复 → 这里每 5 s 巡检一次，掉了就地重新注册。
        adv_lost = {'n': 0, 'logged': 0}

        def _guard_adv():
            try:
                adp2 = bus.get_object(BLUEZ, f'/org/bluez/{bridge.adapter}')
                props = dbus_mod.Interface(adp2, 'org.freedesktop.DBus.Properties')
                active = int(props.Get(f'{BLUEZ}.LEAdvertisingManager1',
                                       'ActiveInstances'))
            except Exception:                 # noqa: BLE001
                return True                   # 查询失败不算"广播掉了"
            if active > 0:
                if adv_lost['n']:
                    bridge.get_logger().info('广播已恢复（ActiveInstances>=1）')
                adv_lost['n'] = 0
                return True
            adv_lost['n'] += 1
            try:
                leadv2 = dbus_mod.Interface(adp2, f'{BLUEZ}.LEAdvertisingManager1')
                try:
                    leadv2.UnregisterAdvertisement(adv.PATH)
                except Exception:             # noqa: BLE001
                    pass                      # 没注册上/已被回收，忽略
                leadv2.RegisterAdvertisement(adv.PATH, {})
                if adv_lost['n'] - adv_lost['logged'] >= 1:
                    adv_lost['logged'] = adv_lost['n']
                    bridge.get_logger().warn(
                        '广播实例掉了（ActiveInstances=0）→ 已重新注册，第 %d 次',
                        adv_lost['n'])
            except Exception as e:            # noqa: BLE001
                if adv_lost['n'] % 6 == 1:    # 每 30 s 最多抱怨一次
                    bridge.get_logger().warn('广播重注册失败：%s', e)
            return True

        GLib.timeout_add_seconds(5, _guard_adv)
        GLib.MainLoop().run()
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            rclpy.shutdown()
        bridge.destroy_node()
    return 0


if __name__ == '__main__':
    sys.exit(main())
