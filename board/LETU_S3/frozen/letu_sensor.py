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
_PINS = {}


def _pins(trig, echo):
    key = (int(trig), int(echo))
    p = _PINS.get(key)
    if p is None:
        t = machine.Pin(key[0], machine.Pin.OUT, value=0)
        e = machine.Pin(key[1], machine.Pin.IN)
        p = (t, e)
        _PINS[key] = p
    return p


def sonar_us(trig, echo, timeout_us=11020):
    try:
        t, e = _pins(trig, echo)
        t.value(0)
        time.sleep_us(2)
        t.value(1)
        time.sleep_us(10)
        t.value(0)
        return machine.time_pulse_us(e, 1, timeout_us)
    except Exception:
        return -1


def sonar_cm(trig, echo):
    us = sonar_us(trig, echo)
    if us < 0:
        return -1
    return int(us / 58.0 + 0.5)


def sonar_mm(trig, echo):
    us = sonar_us(trig, echo)
    if us < 0:
        return -1
    return int(us * 0.17 + 0.5)
