# SR09 I2C 超声波测距（YFROBOT）
# 协议：7 位地址默认 0x74（手册写 8 位 0xE8），寄存器 0x02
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


class SR09:
    def __init__(self, addr=0x74, scl=_SCL, sda=_SDA):
        self.addr = addr
        self.scl = scl
        self.sda = sda
        try:
            self.i2c = machine.I2C(0, scl=machine.Pin(scl),
                                   sda=machine.Pin(sda), freq=_FAST)
        except Exception:
            self.i2c = machine.I2C(0, scl=machine.Pin(scl),
                                   sda=machine.Pin(sda), freq=_SLOW)

    def _speed(self, freq):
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
    def temp(self):
        """模块自身温度，单位 ℃；失败返回 -1.0。"""
        self._speed(_SLOW)
        try:
            self._cmd(0xCC)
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

    # ---------------- 扫描 ----------------
    @staticmethod
    def scan():
        """返回总线上应答的 7 位地址列表（SR09 出厂 0x74）。"""
        try:
            i2c = machine.I2C(0, scl=machine.Pin(_SCL),
                              sda=machine.Pin(_SDA), freq=_SLOW)
            return i2c.scan()
        except Exception:
            return []


# ---------------- 模块级接口（米思齐积木直接调这几行） ----------------
_OBJ = {}


def _get(addr=0x74):
    m = _OBJ.get(addr)
    if m is None:
        m = SR09(addr)
        _OBJ[addr] = m
    return m


def dist_cm(addr=0x74):
    try:
        return _get(addr).dist_cm()
    except Exception:
        return -1


def dist_mm(addr=0x74):
    try:
        return _get(addr).dist_mm()
    except Exception:
        return -1


def temp(addr=0x74):
    try:
        return _get(addr).temp()
    except Exception:
        return -1.0
