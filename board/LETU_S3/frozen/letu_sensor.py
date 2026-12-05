# 板载传感器读取库：米思齐积木只调这里的一行函数，生成代码里不再塞一堆 def。
#   gyro / mpu      陀螺仪（letu 模块的 yaw、角速度、加速度、温度）
#   update          兼容老的「陀螺仪MPU6050 刷新数据」
#   sonar_cm/mm     普通 HC-SR04（Trig/Echo 引脚）
# SR09 IIC 超声波在 sr09.py 里，这里不重复。

import math
import time
import machine

_GYRO_OK = False


def _gyro_init():
    global _GYRO_OK
    if _GYRO_OK:
        return True
    try:
        import letu
        fl = False
        try:
            f = open('/gyro_flip.txt')
            fl = f.read().strip() == '1'
            f.close()
        except Exception:
            fl = False
        if letu.gyro_init(fl) != 0:
            return False
        letu.yaw_reset(0)
        _GYRO_OK = True
        globals()['_gyro_ok'] = True      # 和积木「陀螺仪初始化」共用同一个标记
        return True
    except Exception:
        return False


def gyro(kind='yaw'):
    """kind: yaw / gz / ax / ay / az / temp"""
    try:
        import letu
        if not _gyro_init():
            return 0.0
        if kind == 'yaw':
            return letu.yaw()
        if kind == 'gz':
            return letu.gyro_z()
        if kind == 'ax':
            return letu.acc()[0]
        if kind == 'ay':
            return letu.acc()[1]
        if kind == 'az':
            return letu.acc()[2]
        if kind == 'temp':
            return letu.temp()
        return 0.0
    except Exception:
        return 0.0


def mpu(kind='accx'):
    """兼容旧积木的取数键：accx/accy/accz/anglex/angley/anglez/gyroz/temp"""
    k = str(kind).lower()
    if k == 'accx':
        return gyro('ax')
    if k == 'accy':
        return gyro('ay')
    if k == 'accz':
        return gyro('az')
    if k == 'anglex':
        ax, ay, az = gyro('ax'), gyro('ay'), gyro('az')
        try:
            return math.atan2(-ax, math.sqrt(ay * ay + az * az)) * 57.2958
        except Exception:
            return 0.0
    if k == 'angley':
        ax, ay, az = gyro('ax'), gyro('ay'), gyro('az')
        try:
            return math.atan2(ay, -az) * 57.2958
        except Exception:
            return 0.0
    if k == 'anglez':
        return gyro('yaw')
    if k == 'gyroz':
        return gyro('gz')
    if k == 'temp':
        return gyro('temp')
    return 0.0


def update():
    """老的「陀螺仪MPU6050 刷新数据」：C 层 core0 每 5ms 已在采样，这里只保证初始化。"""
    _gyro_init()


# ---------------- HC-SR04（Trig / Echo 引脚） ----------------
# 和原来 encoder.py 里跑通的写法完全一致：machine.Pin 配置引脚（会自动把
# GPIO39~42 的 IO_MUX 从 JTAG 切回 GPIO），再用 machine.time_pulse_us 量高电平，
# 这个函数是 MicroPython 内核里的 us 级计时，比在 C 里轮询稳。
# 积木生成的代码仍然只有一行 letu_sensor.xxx(...)。

_US_PINS = {}
_US_CFG = {'trig': 0, 'echo': 0, 'th': 20.0, 'interval': 0,
           'active': False, 'count': 0, 'last_cnt': 0, 'last_seen': 0}


def _us_pins(trig, echo):
    key = (trig, echo)
    p = _US_PINS.get(key)
    if p is None:
        p = (machine.Pin(trig, machine.Pin.OUT, value=0),
             machine.Pin(echo, machine.Pin.IN))
        _US_PINS[key] = p
    return p


def _us_read(trig, echo):
    """返回 cm，-1 表示没有回波。"""
    try:
        t, e = _us_pins(int(trig), int(echo))
        t.value(0)
        time.sleep_us(2)
        t.value(1)
        time.sleep_us(10)
        t.value(0)
        us = machine.time_pulse_us(e, 1, 30000)     # 30ms ≈ 500cm
        if us <= 0:
            return -1.0
        return us / 58.0
    except Exception:
        return -1.0


def sonar_cm(trig, echo):
    """超声波测距，单位 cm；-1 = 没有回波/超时"""
    d = _us_read(trig, echo)
    return -1 if d < 0 else int(d + 0.5)


def sonar_mm(trig, echo):
    """超声波测距，单位 mm；-1 = 没有回波/超时"""
    d = _us_read(trig, echo)
    return -1 if d < 0 else int(d * 10 + 0.5)


def sonar_cnt(trig=0, echo=0, th=20, interval=0):
    """触发/读取共用：trig>0 时配置引脚+阈值+最小间隔并清零，返回 0；
    trig=0 时测一次并返回累计计数（边沿触发，离开需连续 50ms 检测不到）。"""
    c = _US_CFG
    if trig and echo:
        c['trig'] = int(trig)
        c['echo'] = int(echo)
        try:
            if float(th) > 0:
                c['th'] = float(th)
        except Exception:
            pass
        c['interval'] = int(interval)
        c['active'] = False
        c['count'] = 0
        c['last_cnt'] = 0
        c['last_seen'] = 0
        _us_pins(int(trig), int(echo))
        return 0
    if not c['trig'] or not c['echo']:
        return 0

    d = _us_read(c['trig'], c['echo'])
    if d < 0:
        d = 180.0                      # 超时按最远处理
    now = time.ticks_ms()
    if d < c['th']:
        if not c['active']:
            ok = (c['interval'] == 0 or c['last_cnt'] == 0
                  or time.ticks_diff(now, c['last_cnt']) >= c['interval'])
            if ok:
                c['count'] += 1
                c['last_cnt'] = now
            c['active'] = True
        c['last_seen'] = now
    elif c['active'] and time.ticks_diff(now, c['last_seen']) > 50:
        c['active'] = False
        c['last_seen'] = 0
    return c['count']
