# SR09 I2C 超声波测距（YFROBOT）
# 地址：手册给的是 8 位写法 0xE8（默认），MicroPython 的 I2C 要 7 位，
#       等于 0xE8 >> 1 = 0x74。本库两个写法都收，> 0x7F 自动折算。
# 寄存器 0x02
#   0xB4 测距 -> mm，带温度补偿，1~500cm，最大耗时约 87ms
#   0xB2 测距 -> us，1~500cm，最大耗时约 32ms
#   0xCC 温度 -> 16 位，高 5 位符号位，其余 * 0.0625℃
# 模块 I2C 上限 100kHz，所以测距时把总线临时降到 100k，读完恢复 400k。

import machine
import time

_SCL = 9
_SDA = 8
_SLOW = 100000
_FAST = 400000


def _a7(addr):
    """统一折算成 7 位地址：0xE8 -> 0x74，0xD0 -> 0x68。"""
    a = int(addr)
    return (a >> 1) if a > 0x7F else a


_BUS = None


def _bus(scl=_SCL, sda=_SDA):
    """和屏幕共用同一条 I2C(0) 总线。
    屏幕（menu.i2c / menu.oled.i2c）已经建过总线时直接复用它——
    自己再 I2C(0, ...) 构造一个会把屏幕那边的外设句柄弄失效，屏幕就不显示了。"""
    global _BUS
    if _BUS is not None:
        return _BUS
    try:
        import menu
        b = getattr(menu, "i2c", None)
        if b is None:
            o = getattr(menu, "oled", None)
            b = getattr(o, "i2c", None)
        if b is not None:
            _BUS = b
            return _BUS
    except Exception:
        pass
    try:
        _BUS = machine.I2C(0, scl=machine.Pin(scl),
                           sda=machine.Pin(sda), freq=_FAST)
    except Exception:
        _BUS = machine.I2C(0, scl=machine.Pin(scl),
                           sda=machine.Pin(sda), freq=_SLOW)
    return _BUS


class SR09:
    def __init__(self, addr=0x74, scl=_SCL, sda=_SDA):
        self.addr = _a7(addr)
        self.addr8 = self.addr << 1
        self.scl = scl
        self.sda = sda
        self.i2c = _bus(scl, sda)

    def _speed(self, freq=400000):
        try:
            self.i2c.init(scl=machine.Pin(self.scl),
                          sda=machine.Pin(self.sda), freq=freq)
        except Exception:
            pass

    def _cmd(self, c):
        self.i2c.writeto_mem(self.addr, 0x02, bytes([c]))

    def _read16(self):
        d = self.i2c.readfrom(self.addr, 2)
        if len(d) < 2:
            return -1
        return (d[0] << 8) | d[1]

    # ---------------- 距离 ----------------
    def dist_mm(self):
        """带温度补偿的距离，单位 mm；失败返回 -1。"""
        self._speed(_SLOW)
        try:
            self._cmd(0xB4)
            time.sleep_ms(90)
            v = self._read16()
        except Exception:
            v = -1
        self._speed(_FAST)
        return v

    def dist_cm(self):
        """距离，单位 cm（四舍五入到整厘米）；失败返回 -1。"""
        mm = self.dist_mm()
        if mm < 0:
            return -1
        return (mm + 5) // 10

    def dist_us(self):
        """不带温度补偿的原始回波时间，单位 us；失败返回 -1。"""
        self._speed(_SLOW)
        try:
            self._cmd(0xB2)
            time.sleep_ms(35)
            v = self._read16()
        except Exception:
            v = -1
        self._speed(_FAST)
        return v

    # ---------------- 温度 ----------------
    def temp(self, bits=12):
        """模块自身温度，单位 ℃；bits: 9/10/11/12（0xC9/0xCA/0xCB/0xCC）。失败返回 -1.0。"""
        cmd = {9: 0xC9, 10: 0xCA, 11: 0xCB, 12: 0xCC}.get(int(bits), 0xCC)
        self._speed(_SLOW)
        try:
            self._cmd(cmd)
            time.sleep_ms(10)
            v = self._read16()
        except Exception:
            v = -1
        self._speed(_FAST)
        if v < 0:
            return -1.0
        if v & 0x8000:               # 高 5 位为 1 = 负温
            return -((~v & 0xFFFF) + 1) * 0.0625
        return v * 0.0625

    # ---------------- 配置类指令 ----------------
    def denoise(self, code=0x70):
        """电源降噪等级：0x70 电池(默认) / 0x71 USB / 0x73 开关电源 / 0x74 高噪音开关电源。
        手册要求发完延时约 2 秒让模块完成配置，这里只等 50ms 就返回，调用方自己留时间。"""
        self._speed(_SLOW)
        try:
            self._cmd(int(code) & 0xFF)
            time.sleep_ms(50)
            ok = True
        except Exception:
            ok = False
        self._speed(_FAST)
        return 0 if ok else -1

    def led(self, on=True):
        """板载 LED 状态显示：0xC0 打开 / 0xC1 关闭。"""
        self._speed(_SLOW)
        try:
            self._cmd(0xC0 if on else 0xC1)
            time.sleep_ms(20)
            ok = True
        except Exception:
            ok = False
        self._speed(_FAST)
        return 0 if ok else -1

    def sleep_mode(self, one_second=False):
        """休眠等待时间：0xC5 = 1 秒 / 0xC4 = 5 秒（默认 5 秒）。"""
        self._speed(_SLOW)
        try:
            self._cmd(0xC5 if one_second else 0xC4)
            time.sleep_ms(20)
            ok = True
        except Exception:
            ok = False
        self._speed(_FAST)
        return 0 if ok else -1

    def set_addr(self, new_addr):
        """把模块地址从当前改成 new_addr（手册写法 8 位，如 0xD0；给 7 位会自动 <<1）。
        序列：0x9A -> 0x92 -> 0x9E -> 新地址，每个间隔 1ms，最后一个等 100ms。"""
        v = int(new_addr)
        if v <= 0x7F:
            v = v << 1                       # 7 位写法折算成手册的 8 位
        self._speed(_SLOW)
        try:
            for c in (0x9A, 0x92, 0x9E):
                self._cmd(c)
                time.sleep_ms(2)
            self._cmd(v & 0xFF)
            time.sleep_ms(120)
            ok = True
        except Exception:
            ok = False
        self._speed(_FAST)
        if ok:
            # 改完地址，缓存里这个对象就失效了
            try:
                _OBJ.pop(self.addr, None)
            except Exception:
                pass
        return 0 if ok else -1

    # ---------------- 扫描 ----------------
    @staticmethod
    def scan():
        """返回总线上应答的 7 位地址列表（屏幕 0x3C，SR09 出厂 0x74）。"""
        try:
            b = _bus()
            b.init(scl=machine.Pin(_SCL), sda=machine.Pin(_SDA), freq=_SLOW)
            r = b.scan()
            b.init(scl=machine.Pin(_SCL), sda=machine.Pin(_SDA), freq=_FAST)
            return r
        except Exception:
            return []


# ---------------- 模块级接口（米思齐积木直接调这几行） ----------------
_OBJ = {}


def _get(addr=0xE8):
    a = _a7(addr)
    m = _OBJ.get(a)
    if m is None:
        m = SR09(a)
        _OBJ[a] = m
    return m


def dist_cm(addr=0xE8):
    try:
        return _get(addr).dist_cm()
    except Exception:
        return -1


def dist_mm(addr=0xE8):
    try:
        return _get(addr).dist_mm()
    except Exception:
        return -1


def temp(addr=0xE8, bits=12):
    try:
        return _get(addr).temp(bits)
    except Exception:
        return -1.0


def denoise(addr=0xE8, code=0x70):
    try:
        return _get(addr).denoise(code)
    except Exception:
        return -1


def led(addr=0xE8, on=True):
    try:
        return _get(addr).led(bool(on))
    except Exception:
        return -1


def sleep_mode(addr=0xE8, one_second=False):
    try:
        return _get(addr).sleep_mode(bool(one_second))
    except Exception:
        return -1


def set_addr(old=0xE8, new=0xD0):
    try:
        return _get(old).set_addr(new)
    except Exception:
        return -1
