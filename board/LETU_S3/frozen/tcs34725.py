# tcs34725.py —— TCS34725 / TCS34727 RGB 颜色传感器（对应 Adafruit_TCS34725）
#
# Arduino 口径：
#   Adafruit_TCS34725 tcs = Adafruit_TCS34725(TCS34725_INTEGRATIONTIME_24MS, TCS34725_GAIN_4X);
#   if (tcs.begin(0x29)) { ... } else { Serial.println("No TCS34725 found"); }
#   tcs.getRawData(&r, &g, &b, &c);
#
# 本模块：begin() 失败返回 False（和 Arduino 一样，不抛异常，学生程序不会崩），
#        getRawData() 返回 (r, g, b, c) 四元组。
#
# 注意：和 OLED(0x3C)、MPU6050(0x68) 共用 I2C0（SCL=9 / SDA=8），地址 0x29 不冲突。
#       MicroPython 允许在已安装的 I2C(0) 上再建对象，也可以把已有的 i2c 传进来。
#
# 用法：
#   import tcs34725
#   t = tcs34725.TCS34725()            # 默认 ATIME=24ms, GAIN=4X
#   if t.begin():
#       r, g, b, c = t.getRawData()
#       print(r, g, b, c)
#   i2c = machine.I2C(0, scl=9, sda=8)  # 想复用同一条总线
#   t2 = tcs34725.TCS34725(i2c)

from machine import I2C, Pin
import time

TCS34725_ADDR = 0x29

_REG_ENABLE = 0x00
_REG_ATIME = 0x01
_REG_WTIME = 0x03
_REG_CONTROL = 0x0F
_REG_ID = 0x12
_REG_STATUS = 0x13
_REG_CDATA = 0x14      # C/R/G/B 各 2 字节，从 0x14 起连续 8 字节

_CMD = 0x80            # 命令位
_CMD_AUTO = 0xA0       # 命令位 + 自增

_EN_PON = 0x01
_EN_AEN = 0x02
_ST_AVALID = 0x01

# 集成时间（写入 ATIME 的原始值）
INTEGRATIONTIME_2_4MS = 0xFF
INTEGRATIONTIME_24MS = 0xF6
INTEGRATIONTIME_50MS = 0xEB
INTEGRATIONTIME_101MS = 0xD5
INTEGRATIONTIME_154MS = 0xC0
INTEGRATIONTIME_700MS = 0x00

# 增益（写入 CONTROL 的原始值）
GAIN_1X = 0x00
GAIN_4X = 0x01
GAIN_16X = 0x02
GAIN_60X = 0x03

# ATIME 对应的实际积分时间(ms)，用于等转换
_ATIME_MS = {
    0xFF: 3, 0xF6: 24, 0xEB: 50, 0xD5: 101, 0xC0: 154, 0x00: 700,
}


class TCS34725:
    def __init__(self, i2c=None, addr=TCS34725_ADDR, atime=INTEGRATIONTIME_24MS,
                 gain=GAIN_4X, scl=9, sda=8, freq=400000):
        self.addr = addr
        self.atime = atime
        self.gain = gain
        self.ok = False
        if i2c is None:
            try:
                i2c = I2C(0, scl=Pin(scl), sda=Pin(sda), freq=freq)
            except Exception:
                i2c = None
        self.i2c = i2c

    # ---------- 底层寄存器 ----------
    def _w8(self, reg, val):
        self.i2c.writeto_mem(self.addr, _CMD | reg, bytes((val & 0xFF,)))

    def _r8(self, reg):
        return self.i2c.readfrom_mem(self.addr, _CMD | reg, 1)[0]

    def _rblock(self, reg, n):
        return self.i2c.readfrom_mem(self.addr, _CMD_AUTO | reg, n)

    # ---------- 初始化 ----------
    def begin(self):
        """返回 True = 找到器件；False = 找不到（对应 Arduino 的 tcs.begin() 返回值）"""
        if self.i2c is None:
            return False
        try:
            self._w8(_REG_ENABLE, _EN_PON)      # 上电
            time.sleep_ms(3)
            ident = self._r8(_REG_ID)
            if ident not in (0x44, 0x4D, 0x4E):  # 0x44=TCS34725, 0x4D=TCS34727
                return False
            self._w8(_REG_ATIME, self.atime)
            self._w8(_REG_CONTROL, self.gain)
            self._w8(_REG_ENABLE, _EN_PON | _EN_AEN)
            self.ok = True
            return True
        except Exception:
            return False

    def integration_ms(self):
        return _ATIME_MS.get(self.atime, 24)

    # ---------- 读原始值 ----------
    def getRawData(self, wait_ms=None):
        """返回 (r, g, b, c)；没初始化成功返回 None（不抛异常）"""
        if not self.ok:
            return None
        if wait_ms is None:
            wait_ms = self.integration_ms() + 10
        t0 = time.ticks_ms()
        while True:
            try:
                if self._r8(_REG_STATUS) & _ST_AVALID:
                    break
            except Exception:
                return None
            if time.ticks_diff(time.ticks_ms(), t0) > wait_ms:
                break
            time.sleep_ms(2)
        try:
            d = self._rblock(_REG_CDATA, 8)
        except Exception:
            return None
        c = d[0] | (d[1] << 8)
        r = d[2] | (d[3] << 8)
        g = d[4] | (d[5] << 8)
        b = d[6] | (d[7] << 8)
        return (r, g, b, c)

    # 名字别名，方便 Python 风格调用
    raw = getRawData

    def rgb255(self):
        """把原始值按 C 归一化成 0~255 的 (r, g, b)，做颜色判断时更直观"""
        v = self.getRawData()
        if not v:
            return None
        r, g, b, c = v
        if c == 0:
            return (0, 0, 0)
        return (r * 255 // c, g * 255 // c, b * 255 // c)

    def set_integration(self, atime):
        self.atime = atime
        if self.ok:
            try:
                self._w8(_REG_ATIME, atime)
            except Exception:
                pass

    def set_gain(self, gain):
        self.gain = gain
        if self.ok:
            try:
                self._w8(_REG_CONTROL, gain)
            except Exception:
                pass

    def power(self, on):
        if self.i2c is None:
            return
        try:
            self._w8(_REG_ENABLE, (_EN_PON | _EN_AEN) if on else 0)
        except Exception:
            pass
