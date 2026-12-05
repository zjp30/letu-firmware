# follower.py —— LetuFollower 的 Python 版
# 和原 C 库同名同参，底层用 letu（电机/编码器）+ motorrun（光电）。
# 原库里注释掉的 linefollower_twolight_doubleMode 没有搬。
import time, letu, motorrun as mr

LINE_BLACK = 0
LINE_WHITE = 1

_line_mode = LINE_BLACK

# 编码器口径：每圈 1040 计数，轮径 5.6cm
ENC_PR = 1040
CM_PER_ENC = 3.1415926 * 5.6 / ENC_PR


def SetLineMode(mode):
    global _line_mode
    _line_mode = mode
    try:
        letu.line_mode(mode)      # 同步给 C 端巡线函数
    except Exception:
        pass


def GetLineMode():
    return _line_mode


def isOnLine(val, yuzhi):
    if _line_mode == LINE_BLACK:
        return val < yuzhi
    return val > yuzhi


def _constrain(v, lo, hi):
    return lo if v < lo else (hi if v > hi else v)


def _map(x, a, b, c, d):
    return c + (x - a) * (d - c) // (b - a)


def _ms():
    return time.ticks_ms()


def _stop():
    mr.motorRun12(0, 0)


# ---------------- 对齐 ----------------
def alignToLine(goBack, Kp, Kd, alignErrThresh):
    """对齐到线：循环在 C（letu.align_to_line）"""
    return letu.align_to_line(1 if goBack else 0, Kp, Kd, alignErrThresh)


def alignVerticalLine(Kp, Kd, alignErrThresh):
    """垂直线对齐：循环在 C（letu.align_vertical_line）"""
    return letu.align_vertical_line(Kp, Kd, alignErrThresh)


# ---------------- 转向类 ----------------
def turnStopAtLine(direction, lightSensorID, speed, threshold, passLineStop):
    """原地转到压线停：循环在 C（letu.turn_stop_at_line）"""
    return letu.turn_stop_at_line(direction, lightSensorID, speed, threshold,
                                  1 if passLineStop else 0)


def Turn_in_place(isLeftTurn, speed, kp, yuzhi, turnCount, IsFengming):
    """转角到线：循环在 C（letu.turn_in_place）"""
    return letu.turn_in_place(1 if isLeftTurn else 0, speed, kp, yuzhi,
                              turnCount, 1 if IsFengming else 0)


def rotate_by_seeline(lspeed, rspeed, lightID, seeyuzhi, delayed):
    """转到压线：循环在 C（letu.rotate_by_seeline）"""
    return letu.rotate_by_seeline(lspeed, rspeed, lightID, seeyuzhi, delayed)


# ---------------- 单光巡线 ----------------
def linefollower_onelight_byline_yuZhi(direction, speedMin, speedMax, Kp, Ki, Kd, lightID, yuZhi):
    """单光巡线到压线：循环在 C（letu.line_one_yuzhi）"""
    return letu.line_one_yuzhi(direction, speedMin, speedMax, Kp, Ki, Kd, lightID, yuZhi)


def linefollower_onelight_byline_time(direction, speedMin, speedMax, Kp, Ki, Kd, lightID, delayed):
    """单光巡线按时间：循环在 C（letu.line_one_time）"""
    return letu.line_one_time(direction, speedMin, speedMax, Kp, Ki, Kd, lightID, delayed)


# ---------------- 双光巡线 ----------------
def linefollower_twolight_byJunction(junctionSign, junctionCountTarget, speedMin, speedMax, Kp, Ki, Kd, seeyuzhi, delayed):
    """双光巡线数路口：循环在 C（letu.line_two_junction）"""
    return letu.line_two_junction(junctionSign, junctionCountTarget, speedMin, speedMax,
                                  Kp, Ki, Kd, seeyuzhi, delayed)


def linefollower_twolight_byTime(speedMin, speedMax, Kp, Ki, Kd, OFFLINE_THRESHOLD, iTime):
    """双光按时间含脱线找回：循环在 C（letu.line_two_time）"""
    return letu.line_two_time(speedMin, speedMax, Kp, Ki, Kd, OFFLINE_THRESHOLD, iTime)


_index_c = 0
_I_c = 0
_err_c = 0


def linefollower_twolight_byCondition(speedMin, speedMax, Kp, Ki, Kd):
    """原库里的“单步”版本：每调用一次走一步，进度和积分在模块里保持（对应原库的 static）。"""
    global _index_c, _I_c, _err_c
    leftValue = mr.GetLightVal(2)
    rightValue = mr.GetLightVal(1)
    if _line_mode == LINE_BLACK:
        error = leftValue - rightValue
    else:
        error = rightValue - leftValue
    _I_c += error
    _I_c = _constrain(_I_c, -5, 5)
    DIR = Kp * error + (Ki * _I_c + Kd * (error - _err_c))
    _err_c = error
    if speedMax > speedMin and _index_c < speedMax - speedMin:
        _index_c += 1
    addspeed = speedMin + _index_c
    mr.motorRun12(int(addspeed + DIR), int(addspeed - DIR))
    time.sleep_ms(2)


# ---------------- 四光巡线 ----------------
def linefollower_fourlight_byTime(speedMin, speedMax, Kp, Ki, Kd, iTime):
    """四光按时间：循环在 C（letu.line_four_time）"""
    return letu.line_four_time(speedMin, speedMax, Kp, Ki, Kd, iTime)


def linefollower_fourlight_byJunction(junctionSign, junctionCountTarget, speedMin, speedMax, Kp, Ki, Kd, seeyuzhi, distance):
    """四路光电巡线 + 数路口：整段循环在 C 里跑（letu.line_four_junction），
    Python 只下发参数，中途不再逐轮过解释器。"""
    return letu.line_four_junction(junctionSign, junctionCountTarget,
                                   speedMin, speedMax, Kp, Ki, Kd,
                                   seeyuzhi, distance, _line_mode)


def linefollower_fourlight_rodeCome(offlineSign, targetCount, speedMin, speedMax, Kp, Ki, Kd, seeyuzhi, distance):
    """四光数脱线：循环在 C（letu.line_four_rodecome）"""
    return letu.line_four_rodecome(offlineSign, targetCount, speedMin, speedMax,
                                   Kp, Ki, Kd, seeyuzhi, distance, _line_mode)


# ---------------- 直线/刹车（对应 LetuEncoder::driveStraight、encoderBrake） ----------------
# 原库这里是 encoder1.driveStraight(...)，用同一套 LetuEncoder 实现
_enc = None


def driveStraight(forward, minSpeed, maxSpeed, syncKp, syncKi, syncKd, distance):
    """编码直线：闭环在 C（letu.drive_straight）"""
    return letu.drive_straight(1 if forward else 0, minSpeed, maxSpeed,
                               syncKp, syncKi, syncKd, distance)


def encoderBrake(finalSpeed, encoderBackStep=1, timeoutMs=20):
    """编码刹车：在 C（letu.encoder_brake）"""
    return letu.encoder_brake(finalSpeed, encoderBackStep, timeoutMs)
