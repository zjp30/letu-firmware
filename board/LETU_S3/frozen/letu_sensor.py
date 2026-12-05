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
# 时序在 C 层 letu.sonar()/letu.sonar_cnt() 里做（GPIO 轮询，us 级），
# 这里只做类型转换和兜底，积木生成代码永远只有一行 letu_sensor.xxx(...)。

def sonar_cm(trig, echo):
    """-1 = 没有回波/超时；-2 = 固件里没有 letu.sonar（固件太旧，要刷 20261205j 及以后）"""
    try:
        import letu
        d = letu.sonar(int(trig), int(echo))
        return -1 if d < 0 else int(d + 0.5)
    except AttributeError:
        return -2
    except Exception:
        return -1


def sonar_mm(trig, echo):
    try:
        import letu
        d = letu.sonar(int(trig), int(echo))
        return -1 if d < 0 else int(d * 10 + 0.5)
    except AttributeError:
        return -2
    except Exception:
        return -1


def sonar_cnt(trig=0, echo=0, th=20, interval=0):
    """触发/读取共用：trig>0 时配置引脚+阈值+最小间隔并清零，返回 0；
    trig=0 时测一次并返回累计计数（边沿触发，离开需连续 50ms 检测不到）。"""
    try:
        import letu
        return letu.sonar_cnt(int(trig), int(echo), float(th), int(interval))
    except AttributeError:
        return -2
    except Exception:
        return 0
