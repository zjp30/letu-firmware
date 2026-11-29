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
    lastErrL = 0
    lastErrR = 0
    d = 1 if goBack else -1
    thr = 50
    stableNeed = 5
    stableCnt = 0
    t0 = _ms()
    while time.ticks_diff(_ms(), t0) < 1500:
        L = mr.GetLightVal(3)
        R = mr.GetLightVal(0)
        if _line_mode == LINE_BLACK:
            errL = L - thr
            errR = R - thr
        else:
            errL = thr - L
            errR = thr - R
        ls = (errL * Kp + (errL - lastErrL) * Kd) * d
        rs = (errR * Kp + (errR - lastErrR) * Kd) * d
        mr.motorControl(1, int(_constrain(ls, -60, 60)))
        mr.motorControl(2, int(_constrain(rs, -60, 60)))
        lastErrL = errL
        lastErrR = errR
        time.sleep_ms(1)
        if abs(errL) < alignErrThresh and abs(errR) < alignErrThresh:
            stableCnt += 1
            if stableCnt >= stableNeed:
                break
        else:
            stableCnt = 0
    _stop()


def alignVerticalLine(Kp, Kd, alignErrThresh):
    lastTurnErr = 0
    thr = 50
    stableNeed = 2
    minTurnPower = 10
    stableCnt = 0
    t0 = _ms()
    while time.ticks_diff(_ms(), t0) < 1000:
        L = mr.GetLightVal(2)
        R = mr.GetLightVal(1)
        if _line_mode == LINE_BLACK:
            errL = L - thr
            errR = R - thr
        else:
            errL = thr - L
            errR = thr - R
        turnErr = errL - errR
        turnSpeed = turnErr * Kp + (turnErr - lastTurnErr) * Kd
        if turnSpeed > 0 and turnSpeed < minTurnPower:
            turnSpeed = minTurnPower
        elif turnSpeed < 0 and turnSpeed > -minTurnPower:
            turnSpeed = -minTurnPower
        turnSpeed = int(_constrain(turnSpeed, -60, 60))
        mr.motorControl(1, turnSpeed)
        mr.motorControl(2, -turnSpeed)
        lastTurnErr = turnErr
        time.sleep_ms(1)
        if _line_mode == LINE_BLACK:
            aligned = errL > alignErrThresh and errR > alignErrThresh
        else:
            aligned = errL < alignErrThresh and errR < alignErrThresh
        if aligned:
            stableCnt += 1
            if stableCnt >= stableNeed:
                break
        else:
            stableCnt = 0
    _stop()


# ---------------- 转向类 ----------------
def turnStopAtLine(direction, lightSensorID, speed, threshold, passLineStop):
    if direction == 1:
        l, r = -speed, speed
    else:
        l, r = speed, -speed
    while isOnLine(mr.GetLightVal(lightSensorID), threshold):
        mr.motorRun12(l, r)
    while not isOnLine(mr.GetLightVal(lightSensorID), threshold):
        mr.motorRun12(l, r)
    if passLineStop:
        while isOnLine(mr.GetLightVal(lightSensorID), threshold):
            mr.motorRun12(l, r)
    _stop()


def Turn_in_place(isLeftTurn, speed, kp, yuzhi, turnCount, IsFengming):
    kd = 0.2
    for _ in range(turnCount):
        if isLeftTurn:
            sl, sr = -speed, speed
        else:
            sl, sr = speed, -speed
        mr.motorRun12(sl, sr)
        time.sleep_ms(100)
        while True:
            s3 = mr.GetLightVal(3)
            s0 = mr.GetLightVal(0)
            s2 = mr.GetLightVal(2)
            s1 = mr.GetLightVal(1)
            if (isLeftTurn and isOnLine(s3, yuzhi)) or ((not isLeftTurn) and isOnLine(s0, yuzhi)):
                if isLeftTurn:
                    mr.motorRun12(-15, 15)
                else:
                    mr.motorRun12(15, -15)
                continue
            if (isLeftTurn and isOnLine(s2, yuzhi)) or ((not isLeftTurn) and isOnLine(s1, yuzhi)):
                _stop()
                break
        lasterr = 0
        t0 = _ms()
        while time.ticks_diff(_ms(), t0) < 100:
            s2 = mr.GetLightVal(2)
            s1 = mr.GetLightVal(1)
            err = (s2 - s1) if isLeftTurn else (s1 - s2)
            dirpwm = kp * err + kd * (err - lasterr)
            if isLeftTurn:
                sl, sr = dirpwm, -dirpwm
            else:
                sl, sr = -dirpwm, dirpwm
            lasterr = err
            mr.motorRun12(int(sl), int(sr))
            time.sleep_ms(1)
        _stop()
    if turnCount > 0 and IsFengming:
        mr.MC_SPEAKER(50, 1)


def rotate_by_seeline(lspeed, rspeed, lightID, seeyuzhi, delayed):
    while True:
        mr.motorRun12(lspeed, rspeed)
        if isOnLine(mr.GetLightVal(lightID), seeyuzhi):
            break
    if delayed > 0:
        mr.motorRun12(30, 30)
        time.sleep_ms(delayed)
    _stop()
    mr.MC_SPEAKER(50, 1)


# ---------------- 单光巡线 ----------------
def linefollower_onelight_byline_yuZhi(direction, speedMin, speedMax, Kp, Ki, Kd, lightID, yuZhi):
    error = 0
    errorLast = 0
    I = 0
    Index = 0
    lightyuzhi = 50
    while not isOnLine(mr.GetLightVal(lightID), yuZhi):
        v = mr.GetLightVal(lightID)
        if _line_mode == LINE_BLACK:
            error = (lightyuzhi - v) if direction else (v - lightyuzhi)
        else:
            error = (v - lightyuzhi) if direction else (lightyuzhi - v)
        P = error
        I += error
        I = _constrain(I, -1000, 1000)
        I = _map(I, -1000, 1000, -5, 5)
        D = error - errorLast
        DIR = Kp * P + (Ki * I + Kd * D)
        errorLast = error
        if speedMax > speedMin:
            if Index < speedMax - speedMin:
                Index += 1
            addspeed = speedMin + Index
        else:
            addspeed = speedMin
        mr.motorRun12(int(addspeed + DIR), int(addspeed - DIR))
        time.sleep_ms(2)
    _stop()


def linefollower_onelight_byline_time(direction, speedMin, speedMax, Kp, Ki, Kd, lightID, delayed):
    error = 0
    errorLast = 0
    I = 0
    Index = 0
    lightyuzhi = 50
    t0 = _ms()
    while time.ticks_diff(_ms(), t0) < delayed:
        v = mr.GetLightVal(lightID)
        if _line_mode == LINE_BLACK:
            error = lightyuzhi - v
        else:
            error = v - lightyuzhi
        if not direction:
            error = -error
        P = error
        I += error
        I = _constrain(I, -1000, 1000)
        I = _map(I, -1000, 1000, -5, 5)
        D = error - errorLast
        DIR = Kp * P + Ki * I + Kd * D
        errorLast = error
        if speedMax > speedMin and Index < speedMax - speedMin:
            Index += 1
        addspeed = speedMin + Index
        mr.motorRun12(int(addspeed + DIR), int(addspeed - DIR))
        time.sleep_ms(2)
    _stop()


# ---------------- 双光巡线 ----------------
def linefollower_twolight_byJunction(junctionSign, junctionCountTarget, speedMin, speedMax, Kp, Ki, Kd, seeyuzhi, delayed):
    error = 0
    errorLast = 0
    I = 0
    Index = 0
    junctionCounter = 0
    inJunction = False
    lastJunctionTime = 0
    addspeed = speedMin
    while junctionCounter < junctionCountTarget:
        leftValue = mr.GetLightVal(2)
        rightValue = mr.GetLightVal(1)
        if _line_mode == LINE_BLACK:
            error = leftValue - rightValue
        else:
            error = rightValue - leftValue
        P = error
        I += error
        I = _constrain(I, -1000, 1000)
        I = _map(I, -1000, 1000, -5, 5)
        D = error - errorLast
        DIR = Kp * P + Ki * I + Kd * D
        errorLast = error
        if speedMax > speedMin and Index < speedMax - speedMin:
            Index += 1
        addspeed = speedMin + Index
        mr.motorRun12(int(addspeed + DIR), int(addspeed - DIR))
        if junctionSign == 1:
            hit = isOnLine(rightValue, seeyuzhi)
        elif junctionSign == 4:
            hit = isOnLine(leftValue, seeyuzhi)
        elif junctionSign == 14:
            hit = isOnLine(rightValue, seeyuzhi) and isOnLine(leftValue, seeyuzhi)
        elif junctionSign == 104:
            hit = isOnLine(rightValue, seeyuzhi) or isOnLine(leftValue, seeyuzhi)
        else:
            hit = False
        if hit:
            if (not inJunction) and time.ticks_diff(_ms(), lastJunctionTime) > 10:
                inJunction = True
                junctionCounter += 1
                lastJunctionTime = _ms()
        else:
            inJunction = False
        time.sleep_ms(1)
    if delayed > 0:
        mr.motorRun12(int(addspeed), int(addspeed))
        time.sleep_ms(delayed)
    _stop()


def linefollower_twolight_byTime(speedMin, speedMax, Kp, Ki, Kd, OFFLINE_THRESHOLD, iTime):
    error = 0
    errorLast = 0
    I = 0
    Index = 0
    addspeed = speedMin
    last_light = 0
    offLineCount = 0
    isOffLine = False
    thr = 50
    t0 = _ms()
    while time.ticks_diff(_ms(), t0) < iTime:
        leftValue = mr.GetLightVal(2)
        rightValue = mr.GetLightVal(1)
        if isOnLine(leftValue, thr):
            last_light = 1
        if isOnLine(rightValue, thr):
            last_light = 2
        if (not isOnLine(leftValue, thr)) and (not isOnLine(rightValue, thr)):
            offLineCount += 1
            if offLineCount >= OFFLINE_THRESHOLD and not isOffLine:
                isOffLine = True
        else:
            offLineCount = 0
            isOffLine = False
            I = 0
        if isOffLine:
            searchCount = 0
            while searchCount < 2000:
                leftValue = mr.GetLightVal(2)
                rightValue = mr.GetLightVal(1)
                if isOnLine(leftValue, thr) or isOnLine(rightValue, thr):
                    isOffLine = False
                    offLineCount = 0
                    addspeed = speedMin
                    I = 0
                    break
                if last_light == 1:
                    mr.motorRun12(0, int(_constrain(addspeed * 0.8, 25, 50)))
                else:
                    mr.motorRun12(int(_constrain(addspeed * 0.8, 25, 50)), 0)
                searchCount += 1
                time.sleep_ms(2)
            if searchCount >= 2000:
                _stop()
                time.sleep_ms(200)
                offLineCount = 0
        else:
            if _line_mode == LINE_BLACK:
                error = leftValue - rightValue
            else:
                error = rightValue - leftValue
            P = error
            I += error
            I = _constrain(I, -5, 5)
            D = error - errorLast
            DIR = Kp * P + (Ki * I + Kd * D)
            errorLast = error
            if speedMax > speedMin and Index < speedMax - speedMin:
                Index += 1
            addspeed = speedMin + Index
            mr.motorRun12(int(addspeed + DIR), int(addspeed - DIR))
            time.sleep_ms(2)
    _stop()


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
    error = 0
    errorLast = 0
    I = 0
    Index = 0
    addspeed = speedMin
    isOffLine = False
    t0 = _ms()
    while time.ticks_diff(_ms(), t0) < iTime:
        s0 = mr.GetLightVal(0)
        s1 = mr.GetLightVal(1)
        s2 = mr.GetLightVal(2)
        s3 = mr.GetLightVal(3)
        touchLeft = isOnLine(s3, 50)
        touchRight = isOnLine(s0, 50)
        if touchLeft or touchRight:
            mr.motorRun12(22, 22)
            time.sleep_ms(100)
            isOffLine = True
        else:
            isOffLine = False
        if isOffLine:
            searchCount = 0
            while searchCount < 2000 and time.ticks_diff(_ms(), t0) < iTime:
                onL = isOnLine(mr.GetLightVal(2), 50)
                onR = isOnLine(mr.GetLightVal(1), 50)
                if onL or onR:
                    isOffLine = False
                    addspeed = speedMin
                    I = 0
                    Index = 0
                    break
                if touchLeft:
                    mr.motorRun12(0, int(_constrain(addspeed * 0.85, 22, 50)))
                else:
                    mr.motorRun12(int(_constrain(addspeed * 0.85, 22, 50)), 0)
                searchCount += 1
                time.sleep_ms(2)
        else:
            if _line_mode == LINE_BLACK:
                error = s2 - s1
            else:
                error = s1 - s2
            P = error
            I += error
            I = _constrain(I, -5, 5)
            D = error - errorLast
            DIR = Kp * P + (Ki * I + Kd * D)
            errorLast = error
            if speedMax > speedMin and Index < speedMax - speedMin:
                Index += 1
            addspeed = speedMin + Index
            mr.motorRun12(int(addspeed + DIR), int(addspeed - DIR))
            time.sleep_ms(2)
    _stop()


def linefollower_fourlight_byJunction(junctionSign, junctionCountTarget, speedMin, speedMax, Kp, Ki, Kd, seeyuzhi, distance):
    error = 0
    errorLast = 0
    I = 0
    Index = 0
    addspeed = speedMin
    junctionCounter = 0
    inJunction = False
    lastJunctionTime = 0
    while junctionCounter < junctionCountTarget:
        jl = mr.GetLightVal(3)
        jr = mr.GetLightVal(0)
        leftValue = mr.GetLightVal(2)
        rightValue = mr.GetLightVal(1)
        if _line_mode == LINE_BLACK:
            error = leftValue - rightValue
        else:
            error = rightValue - leftValue
        P = error
        I += error
        I = _constrain(I, -5, 5)
        D = error - errorLast
        DIR = Kp * P + Ki * I + Kd * D
        errorLast = error
        if speedMax > speedMin and Index < speedMax - speedMin:
            Index += 1
        addspeed = speedMin + Index
        mr.motorRun12(int(addspeed + DIR), int(addspeed - DIR))
        if junctionSign == 1:
            hit = isOnLine(jr, seeyuzhi)
        elif junctionSign == 4:
            hit = isOnLine(jl, seeyuzhi)
        elif junctionSign == 14:
            hit = isOnLine(jl, seeyuzhi) and isOnLine(jr, seeyuzhi)
        elif junctionSign == 104:
            hit = isOnLine(jl, seeyuzhi) or isOnLine(jr, seeyuzhi)
        else:
            hit = False
        if hit:
            if (not inJunction) and time.ticks_diff(_ms(), lastJunctionTime) > 50:
                inJunction = True
                junctionCounter += 1
                lastJunctionTime = _ms()
        else:
            inJunction = False
        time.sleep_ms(1)
    if distance > 0:
        driveStraight(True, 20, 20, 0.5, 0.006, 0.01, distance)
    _stop()
    time.sleep_ms(25)


def linefollower_fourlight_rodeCome(offlineSign, targetCount, speedMin, speedMax, Kp, Ki, Kd, seeyuzhi, distance):
    error = 0
    errorLast = 0
    I = 0
    Index = 0
    addspeed = speedMin
    offlineCounter = 0
    isOffLine = False
    wasOffLine = False
    lastCountTime = 0
    while offlineCounter < targetCount:
        s0 = mr.GetLightVal(0)
        s1 = mr.GetLightVal(1)
        s2 = mr.GetLightVal(2)
        s3 = mr.GetLightVal(3)
        touchLeft = isOnLine(s3, seeyuzhi)
        touchRight = isOnLine(s0, seeyuzhi)
        wasOffLine = isOffLine
        if touchLeft or touchRight:
            if not wasOffLine:
                mr.motorRun12(22, 22)
                time.sleep_ms(50)
            isOffLine = True
        else:
            isOffLine = False
        if isOffLine and (not wasOffLine):
            if offlineSign == 1:
                cond = touchRight and not touchLeft
            elif offlineSign == 4:
                cond = touchLeft and not touchRight
            elif offlineSign == 14:
                cond = touchLeft and touchRight
            elif offlineSign == 104:
                cond = touchLeft or touchRight
            else:
                cond = False
            if cond and time.ticks_diff(_ms(), lastCountTime) > 300:
                offlineCounter += 1
                lastCountTime = _ms()
                if offlineCounter >= targetCount:
                    _stop()
                    break
        if isOffLine:
            searchCount = 0
            while searchCount < 2000:
                onL = isOnLine(mr.GetLightVal(2), seeyuzhi)
                onR = isOnLine(mr.GetLightVal(1), seeyuzhi)
                if onL or onR:
                    isOffLine = False
                    addspeed = speedMin
                    I = 0
                    Index = 0
                    break
                if touchLeft:
                    mr.motorRun12(0, int(_constrain(addspeed, speedMin, 50)))
                else:
                    mr.motorRun12(int(_constrain(addspeed, speedMin, 50)), 0)
                searchCount += 1
                time.sleep_ms(1)
        else:
            if _line_mode == LINE_BLACK:
                error = s2 - s1
            else:
                error = s1 - s2
            P = error
            I += error
            I = _constrain(I, -5, 5)
            D = error - errorLast
            DIR = Kp * P + Ki * I + Kd * D
            errorLast = error
            if speedMax > speedMin and Index < speedMax - speedMin:
                Index += 1
            addspeed = speedMin + Index
            mr.motorRun12(int(addspeed + DIR), int(addspeed - DIR))
            time.sleep_ms(2)
    if distance > 0:
        driveStraight(True, speedMin, speedMin, 0.5, 0.006, 0.01, distance)
        _stop()
        mr.MC_SPEAKER(50, 1)
    _stop()


# ---------------- 直线/刹车（对应 LetuEncoder::driveStraight、encoderBrake） ----------------
def driveStraight(forward, minSpeed, maxSpeed, syncKp, syncKi, syncKd, distance):
    target = int(abs(distance / CM_PER_ENC))
    if target <= 0:
        _stop()
        return
    maxSpeed = int(_constrain(maxSpeed, minSpeed, 100))
    accEnc = target * 0.2
    decEnc = target * 0.3
    s1 = letu.enc(1)
    s2 = letu.enc(2)
    traveled = 0
    corr = 0
    errLast = 0
    lastT = _ms()
    while abs(traveled) < target:
        c1 = letu.enc(1) - s1
        c2 = letu.enc(2) - s2
        traveled = (c1 + c2) // 2
        remain = target - abs(traveled)
        t = abs(traveled)
        if t < accEnc:
            spd = minSpeed + (maxSpeed - minSpeed) * (t / accEnc)
        elif t > target - decEnc:
            spd = minSpeed + (maxSpeed - minSpeed) * (remain / decEnc)
        else:
            spd = maxSpeed
        spd = int(_constrain(spd, minSpeed, 100))
        e = c1 - c2
        corr = int(_constrain(syncKp * e + syncKi * e + syncKd * (e - errLast), -30, 30))
        errLast = e
        if forward:
            mr.motorRun12(spd - corr, spd + corr)
        else:
            mr.motorRun12(-spd - corr, -spd + corr)
        lastT = _ms()
        time.sleep_ms(5)
    _stop()


def encoderBrake(finalSpeed, encoderBackStep=1, timeoutMs=20):
    brakeSpeed = int(_constrain(-finalSpeed * 0.8, -50, 0))
    cur = letu.enc(1)
    target = cur - encoderBackStep
    t0 = _ms()
    while abs(letu.enc(1) - target) > 1 and time.ticks_diff(_ms(), t0) < timeoutMs:
        mr.motorRun12(brakeSpeed, brakeSpeed)
        time.sleep_ms(1)
    _stop()
    time.sleep_ms(10)
