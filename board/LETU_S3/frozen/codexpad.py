# codexpad.py —— CodexPad 蓝牙手柄（对应 Arduino 的 CodexPad + NimBLE 中央端）
#
# 协议（从原库 codex_pad.cpp 逐字节搬过来）：
#
#   广播：设备名 "CodexPad-xxxx"
#         厂商数据(0xFF)：FF FF | "CodexPad" | 版本3字节 | 按键位图(u32 小端) | 按住秒数(u8)
#         → 扫描时靠这段数据判断"是不是我要连的那只手柄"（按键掩码要相等）
#   服务：0xFFA0 → 特征 0xFFA1（notify，8 字节）
#         8 字节 = 按键位图(u32 小端) + 左摇杆X + 左摇杆Y + 右摇杆X + 右摇杆Y（各 1 字节，中心 128）
#   发射功率：服务 0x1804 → 特征 0x2A07，写 1 字节（dBm 有符号）
#
# 和 Arduino 版一致的行为：
#   · scan_and_connect(mask) 扫 1 秒，只连"按键状态 == mask"的那只，多个取 RSSI 最大
#   · update() 每次把最新一帧搬成 current，旧的当 previous，用来判 pressed/released/holding
#   · 按键位定义、轴顺序、中心值 128 完全一样
#
# 用法（积木会生成这样的代码）：
#   import codexpad
#   pad = codexpad.CodexPad()
#   while not pad.scan_and_connect(codexpad.BTN_START | codexpad.BTN_CROSS_A):
#       pass
#   while True:
#       pad.update()
#       if pad.button_state(codexpad.BTN_UP):
#           ...
#       lx = pad.axis_value(codexpad.AXIS_LX)
#
# 遥控麦轮（对应原库 codexpad_remoteControl）：
#   rc = codexpad.RemoteControl(pad, mecanum)
#   while True:
#       rc.update()          # 左摇杆走平移，右摇杆 X 转向，R1 加档 R2 减档

import bluetooth
import time
from micropython import const

# IRQ 事件号（这一版固件的 bluetooth 模块没导出 _IRQ_* 常量，按 MicroPython 源码里的编号写死）
_IRQ_SCAN_RESULT = const(5)
_IRQ_SCAN_DONE = const(6)
_IRQ_PERIPHERAL_CONNECT = const(7)
_IRQ_PERIPHERAL_DISCONNECT = const(8)
_IRQ_GATTC_SERVICE_RESULT = const(9)
_IRQ_GATTC_SERVICE_DONE = const(10)
_IRQ_GATTC_CHARACTERISTIC_RESULT = const(11)
_IRQ_GATTC_CHARACTERISTIC_DONE = const(12)
_IRQ_GATTC_DESCRIPTOR_RESULT = const(13)
_IRQ_GATTC_DESCRIPTOR_DONE = const(14)
_IRQ_GATTC_READ_RESULT = const(15)
_IRQ_GATTC_READ_DONE = const(16)
_IRQ_GATTC_WRITE_DONE = const(17)
_IRQ_GATTC_NOTIFY = const(18)
_IRQ_GATTC_INDICATE = const(19)

_SVC_INPUTS = const(0xFFA0)
_CHR_INPUTS = const(0xFFA1)
_SVC_GAP = const(0x1800)
_CHR_NAME = const(0x2A00)
_SVC_TXPOWER = const(0x1804)
_CHR_TXPOWER = const(0x2A07)
_DESC_CCCD = const(0x2902)

# 按键位（和 CodexPad::Button 一模一样）
BTN_UP = 1 << 0
BTN_DOWN = 1 << 1
BTN_LEFT = 1 << 2
BTN_RIGHT = 1 << 3
BTN_SQUARE_X = 1 << 4
BTN_TRIANGLE_Y = 1 << 5
BTN_CROSS_A = 1 << 6
BTN_CIRCLE_B = 1 << 7
BTN_L1 = 1 << 8
BTN_L2 = 1 << 9
BTN_L3 = 1 << 10
BTN_R1 = 1 << 11
BTN_R2 = 1 << 12
BTN_R3 = 1 << 13
BTN_SELECT = 1 << 14
BTN_START = 1 << 15
BTN_HOME = 1 << 16

# 轴序号（和 CodexPad::Axis 一模一样；值域 0~255，中心 128）
AXIS_LX = const(0)
AXIS_LY = const(1)
AXIS_RX = const(2)
AXIS_RY = const(3)
AXIS_CENTER = const(128)

_NAME_PREFIX = "CodexPad-"
_MFR_TAG = b"CodexPad"
_QUEUE_MAX = const(10)


def button_mask(*buttons):
    """把几个按键位或在一起：button_mask(BTN_START, BTN_CROSS_A)"""
    m = 0
    for b in buttons:
        m |= b
    return m


def _ad_items(adv):
    """拆 AD 结构，返回 [(type, value), ...]"""
    out = []
    i = 0
    n = len(adv)
    while i + 1 < n:
        ln = adv[i]
        if ln == 0:
            break
        typ = adv[i + 1]
        out.append((typ, bytes(adv[i + 2:i + 1 + ln])))
        i += ln + 1
    return out


def _u32le(b, i=0):
    return b[i] | (b[i + 1] << 8) | (b[i + 2] << 16) | (b[i + 3] << 24)


def _pick(scan, mask):
    """在扫描结果里挑"名字是 CodexPad-、厂商数据按键状态正好等于 mask、信号最强"的那一个"""
    best = None
    best_rssi = -128
    for rec in scan.values():
        if not rec["name"].startswith(_NAME_PREFIX):
            continue
        mfr = rec["mfr"]
        if mfr is None or len(mfr) < 18:
            continue
        if mfr[0] != 0xFF or mfr[1] != 0xFF or mfr[2:10] != _MFR_TAG:
            continue
        ver_major = mfr[10]
        btn = _u32le(mfr, 13)
        dur = mfr[17]
        if btn != mask:
            continue
        if not (ver_major < 2 or dur >= 1):
            continue
        if rec["rssi"] > best_rssi:
            best_rssi = rec["rssi"]
            best = rec
    return best


class CodexPad:
    def __init__(self):
        self._ble = None
        self._conn = None
        self._ready = False
        self._in_handle = None
        self._end_handle = 0

        self._queue = []
        self._cur = (0, (AXIS_CENTER, AXIS_CENTER, AXIS_CENTER, AXIS_CENTER))
        self._prev = self._cur

        self._scan = {}
        self._scan_done = False
        self._svcs = []
        self._svc_done = False
        self._chars = []
        self._chr_done = False
        self._descs = []
        self._desc_done = False
        self._read_val = None
        self._read_done = False
        self._write_status = None

        self.remote_device_name = ""

    # ---------------- 底层 ----------------
    def _irq(self, event, data):
        try:
            if event == _IRQ_SCAN_RESULT:
                addr_type, addr, adv_type, rssi, adv = data
                key = bytes(addr)
                rec = self._scan.get(key)
                if rec is None:
                    rec = {"addr_type": addr_type, "addr": key, "name": "", "mfr": None, "rssi": -128}
                    self._scan[key] = rec
                if rssi > rec["rssi"]:
                    rec["rssi"] = rssi
                for typ, val in _ad_items(adv):
                    if typ == 0x09 or typ == 0x08:
                        rec["name"] = val.decode("utf-8", "ignore")
                    elif typ == 0xFF:
                        rec["mfr"] = val
            elif event == _IRQ_SCAN_DONE:
                self._scan_done = True

            elif event == _IRQ_PERIPHERAL_CONNECT:
                self._conn = data[0]
            elif event == _IRQ_PERIPHERAL_DISCONNECT:
                self._conn = None
                self._ready = False

            elif event == _IRQ_GATTC_SERVICE_RESULT:
                # conn, start_handle, end_handle, uuid
                self._svcs.append((data[1], data[2], data[3]))
            elif event == _IRQ_GATTC_SERVICE_DONE:
                self._svc_done = True

            elif event == _IRQ_GATTC_CHARACTERISTIC_RESULT:
                # conn, end_handle, value_handle, properties, uuid
                self._chars.append((data[2], data[1], data[3], data[4]))
            elif event == _IRQ_GATTC_CHARACTERISTIC_DONE:
                self._chr_done = True

            elif event == _IRQ_GATTC_DESCRIPTOR_RESULT:
                # conn, handle, uuid
                self._descs.append((data[1], data[2]))
            elif event == _IRQ_GATTC_DESCRIPTOR_DONE:
                self._desc_done = True

            elif event == _IRQ_GATTC_READ_RESULT:
                self._read_val = bytes(data[2])
            elif event == _IRQ_GATTC_READ_DONE:
                self._read_done = True

            elif event == _IRQ_GATTC_WRITE_DONE:
                self._write_status = data[2]

            elif event == _IRQ_GATTC_NOTIFY or event == _IRQ_GATTC_INDICATE:
                if data[1] == self._in_handle and len(data[2]) >= 8:
                    d = data[2]
                    btn = _u32le(d, 0)
                    axes = (d[4], d[5], d[6], d[7])
                    self._queue.append((btn, axes))
                    if len(self._queue) > _QUEUE_MAX:
                        self._queue.pop(0)
        except Exception:
            pass

    def _ensure_ble(self):
        if self._ble is not None:
            return True
        try:
            b = bluetooth.BLE()
            b.active(True)
            b.irq(self._irq)
            self._ble = b
            return True
        except Exception:
            self._ble = None
            return False

    @staticmethod
    def _wait(fn, timeout_ms):
        t = time.ticks_ms()
        while time.ticks_diff(time.ticks_ms(), t) < timeout_ms:
            if fn():
                return True
            time.sleep_ms(5)
        return bool(fn())

    def _reset_local(self):
        self._conn = None
        self._ready = False
        self._in_handle = None
        self._queue = []
        self._cur = (0, (AXIS_CENTER, AXIS_CENTER, AXIS_CENTER, AXIS_CENTER))
        self._prev = self._cur

    # ---------------- 扫描 / 连接 ----------------
    def scan(self, duration_ms=1000):
        """扫一遍，返回 [{name,addr,addr_type,rssi,mfr}, ...]（调试用）"""
        if not self._ensure_ble():
            return []
        self._scan = {}
        self._scan_done = False
        try:
            self._ble.gap_scan(duration_ms, 30000, 30000, True)
        except Exception:
            return []
        self._wait(lambda: self._scan_done, duration_ms + 1500)
        try:
            self._ble.gap_scan(None)
        except Exception:
            pass
        return list(self._scan.values())

    def connect(self, address, timeout_ms=5000):
        """按 MAC 字符串连（"AA:BB:CC:DD:EE:FF"）"""
        s = address.replace(":", "").replace("-", "")
        if len(s) != 12:
            return False
        try:
            raw = bytes.fromhex(s)
        except Exception:
            return False
        return self._connect(0, bytes(reversed(raw)), timeout_ms)

    def _connect(self, addr_type, addr, timeout_ms=5000):
        if not self._ensure_ble():
            return False
        self._reset_local()
        self.remote_device_name = ""
        try:
            self._ble.gap_connect(addr_type, addr, timeout_ms)
        except Exception:
            return False
        if not self._wait(lambda: self._conn is not None, timeout_ms + 2000):
            return False
        if self._setup():
            self._ready = True
            return True
        self.disconnect()
        return False

    def _setup(self):
        conn = self._conn
        ble = self._ble

        # 1) 服务
        self._svcs = []
        self._svc_done = False
        try:
            ble.gattc_discover_services(conn)
        except Exception:
            return False
        if not self._wait(lambda: self._svc_done, 4000):
            return False

        svc_in = None
        svc_gap = None
        for start, end, uuid in self._svcs:
            if uuid == bluetooth.UUID(_SVC_INPUTS):
                svc_in = (start, end)
            elif uuid == bluetooth.UUID(_SVC_GAP):
                svc_gap = (start, end)
        if svc_in is None:
            return False

        # 2) 输入特征
        self._chars = []
        self._chr_done = False
        try:
            ble.gattc_discover_characteristics(conn, svc_in[0], svc_in[1])
        except Exception:
            return False
        if not self._wait(lambda: self._chr_done, 4000):
            return False

        val_h = None
        end_h = 0
        for vh, eh, props, uuid in self._chars:
            if uuid == bluetooth.UUID(_CHR_INPUTS):
                val_h = vh
                end_h = eh
                break
        if val_h is None:
            return False
        self._in_handle = val_h
        self._end_handle = end_h

        # 3) 找 CCCD 并打开通知
        self._descs = []
        self._desc_done = False
        try:
            ble.gattc_discover_descriptors(conn, val_h, end_h if end_h > val_h else val_h + 1)
        except Exception:
            return False
        if not self._wait(lambda: self._desc_done, 4000):
            return False

        cccd = None
        for handle, uuid in self._descs:
            if uuid == bluetooth.UUID(_DESC_CCCD):
                cccd = handle
                break
        if cccd is None:
            return False

        self._write_status = None
        try:
            ble.gattc_write(conn, cccd, b"\x01\x00", 1)   # 1 = 带应答写
        except Exception:
            return False
        if not self._wait(lambda: self._write_status is not None, 3000):
            return False
        if self._write_status != 0:
            return False

        # 4) 顺手把设备名读回来（读不到不影响使用）
        if svc_gap is not None:
            self._chars = []
            self._chr_done = False
            try:
                ble.gattc_discover_characteristics(conn, svc_gap[0], svc_gap[1])
                if self._wait(lambda: self._chr_done, 2000):
                    for vh, eh, props, uuid in self._chars:
                        if uuid == bluetooth.UUID(_CHR_NAME):
                            self._read_val = None
                            self._read_done = False
                            ble.gattc_read(conn, vh)
                            if self._wait(lambda: self._read_done, 2000) and self._read_val:
                                self.remote_device_name = self._read_val.decode("utf-8", "ignore")
                            break
            except Exception:
                pass
        return True

    def scan_and_connect(self, mask, duration_ms=1000, timeout_ms=2000):
        """扫 1 秒，连"按键状态正好等于 mask"的那只手柄（多个取信号最强）"""
        if not self._ensure_ble():
            return False
        self._scan = {}
        self._scan_done = False
        try:
            self._ble.gap_scan(duration_ms, 30000, 30000, True)
        except Exception:
            return False
        self._wait(lambda: self._scan_done, duration_ms + 1500)
        try:
            self._ble.gap_scan(None)
        except Exception:
            pass

        best = _pick(self._scan, mask)
        if best is None:
            return False
        return self._connect(best["addr_type"], best["addr"], timeout_ms)

    def disconnect(self):
        try:
            if self._ble is not None and self._conn is not None:
                self._ble.gap_disconnect(self._conn)
        except Exception:
            pass
        self._reset_local()

    def is_connected(self):
        return self._conn is not None and self._ready

    # ---------------- 输入 ----------------
    def update(self):
        """在循环里一直调；把队列里的下一帧搬成当前状态"""
        if self._conn is None:
            self._ready = False
            return
        self._prev = self._cur
        if self._queue:
            self._cur = self._queue.pop(0)

    def pressed(self, button):
        return (self._prev[0] & button) == 0 and (self._cur[0] & button) != 0

    def released(self, button):
        return (self._prev[0] & button) != 0 and (self._cur[0] & button) == 0

    def holding(self, button):
        return (self._prev[0] & button) != 0 and (self._cur[0] & button) != 0

    def button_state(self, button):
        """按下或持续按住都算 True"""
        return (self._cur[0] & button) != 0

    def button_states(self):
        return self._cur[0]

    def axis_value(self, axis):
        try:
            return self._cur[1][axis]
        except Exception:
            return AXIS_CENTER

    def axis_values(self):
        return self._cur[1]

    def has_axis_value_changed(self, axis, threshold):
        a = self._prev[1][axis]
        b = self._cur[1][axis]
        return a != b and (b == 0 or b == 255 or abs(b - a) >= threshold)

    # ---------------- 发射功率 ----------------
    def set_remote_tx_power(self, dbm):
        """dbm 取 -16~6；连上之后调才有效"""
        if not self.is_connected():
            return False
        conn = self._conn
        ble = self._ble
        try:
            self._svcs = []
            self._svc_done = False
            ble.gattc_discover_services(conn, bluetooth.UUID(_SVC_TXPOWER))
            if not self._wait(lambda: self._svc_done, 3000) or not self._svcs:
                return False
            start, end = self._svcs[0][0], self._svcs[0][1]
            self._chars = []
            self._chr_done = False
            ble.gattc_discover_characteristics(conn, start, end)
            if not self._wait(lambda: self._chr_done, 3000):
                return False
            for vh, eh, props, uuid in self._chars:
                if uuid == bluetooth.UUID(_CHR_TXPOWER):
                    self._write_status = None
                    ble.gattc_write(conn, vh, bytes((dbm & 0xFF,)), 1)
                    if not self._wait(lambda: self._write_status is not None, 2000):
                        return False
                    return self._write_status == 0
        except Exception:
            return False
        return False


# ---------------- 遥控麦轮（对应原库 codexpad_remoteControl） ----------------
class RemoteControl:
    def __init__(self, pad, mec, max_speed=100.0, deadzone=12,
                 invert_lx=False, invert_ly=False, invert_rx=False):
        self.pad = pad
        self.mec = mec
        self.max_speed = max_speed
        self.deadzone = deadzone
        self.invert_lx = invert_lx
        self.invert_ly = invert_ly
        self.invert_rx = invert_rx
        self.speed_level = 3          # 1~5，默认 3（60%）
        self._last_r1 = 0
        self._last_r2 = 0
        self._r1_prev = False
        self._r2_prev = False
        self._repeat_ms = 300

    def _norm(self, raw, invert):
        v = raw - AXIS_CENTER
        if invert:
            v = -v
        av = -v if v < 0 else v
        if av <= self.deadzone:
            return 0.0
        sign = 1.0 if v > 0 else -1.0
        mag = (av - self.deadzone) / float(127 - self.deadzone)
        if mag > 1.0:
            mag = 1.0
        return sign * mag

    def _speed_level_tick(self):
        now = time.ticks_ms()
        r1 = self.pad.button_state(BTN_R1)
        r2 = self.pad.button_state(BTN_R2)
        if r1 and (not self._r1_prev or time.ticks_diff(now, self._last_r1) > self._repeat_ms):
            if self.speed_level < 5:
                self.speed_level += 1
            self._last_r1 = now
        self._r1_prev = r1
        if r2 and (not self._r2_prev or time.ticks_diff(now, self._last_r2) > self._repeat_ms):
            if self.speed_level > 1:
                self.speed_level -= 1
            self._last_r2 = now
        self._r2_prev = r2

    def update(self):
        self.pad.update()
        if not self.pad.is_connected():
            self.mec.mecEquations(0, 0, 0)
            return
        self._speed_level_tick()
        max_spd = self.max_speed * (self.speed_level / 5.0)
        vx = self._norm(self.pad.axis_value(AXIS_LX), self.invert_lx)
        vy = self._norm(self.pad.axis_value(AXIS_LY), self.invert_ly)
        wz = self._norm(self.pad.axis_value(AXIS_RX), self.invert_rx)
        self.mec.mecEquations(vx * max_spd, vy * max_spd, wz * max_spd)


# ---------------- 给积木/新手用的默认实例 ----------------
_default = None
_rc = None


def default():
    global _default
    if _default is None:
        _default = CodexPad()
    return _default


def scan_and_connect(mask):
    return default().scan_and_connect(mask)


def update():
    default().update()


def is_connected():
    return default().is_connected()


def disconnected():
    return not default().is_connected()


def pressed(button):
    return default().pressed(button)


def released(button):
    return default().released(button)


def holding(button):
    return default().holding(button)


def button_state(button):
    return default().button_state(button)


def button_states():
    return default().button_states()


def axis_value(axis):
    return default().axis_value(axis)


def axis_values():
    return default().axis_values()


def remote_control(mec, **kw):
    """一行遥控：每轮循环调一次 remote_control(mec)"""
    global _rc
    if _rc is None or _rc.mec is not mec:
        _rc = RemoteControl(default(), mec, **kw)
    _rc.update()
    return _rc.speed_level
