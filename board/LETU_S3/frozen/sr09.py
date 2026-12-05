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
        """把模块地址从当前改成 new_addr（7 位，如 0x68；8 位是 0xD0）。
        序列：0x9A -> 0x92 -> 0x9E -> 新地址，每个间隔 1ms，最后一个等 100ms。"""
        self._speed(_SLOW)
        try:
            for c in (0x9A, 0x92, 0x9E):
                self._cmd(c)
                time.sleep_ms(2)
            self._cmd(int(new_addr) & 0xFF)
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


def temp(addr=0x74, bits=12):
    try:
        return _get(addr).temp(bits)
    except Exception:
        return -1.0


def denoise(addr=0x74, code=0x70):
    try:
        return _get(addr).denoise(code)
    except Exception:
        return -1


def led(addr=0x74, on=True):
    try:
        return _get(addr).led(bool(on))
    except Exception:
        return -1


def sleep_mode(addr=0x74, one_second=False):
    try:
        return _get(addr).sleep_mode(bool(one_second))
    except Exception:
        return -1


def set_addr(old=0x74, new=0x68):
    try:
        return _get(old).set_addr(new)
    except Exception:
        return -1
