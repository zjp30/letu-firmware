# mecanum.py —— MecanumWheel 的 Python 版（核心层）
#
# 与原 C++ 库同名同语义、同参数口径：
#   MecanumWheel(base=17.5, track=8.0, radius=5.8, maxSpeed=100)
#   mw.mecEquations(vx, vy, wz) / mw.move() / mw.mecMoveByAngle(...) / mw.rotateToTarget(...)
#
# 依赖 letu 的 5ms 快照：编码器 letu.enc()、航向 letu.yaw() 都是读缓存，单次几 us。
# 原来 C 里的 encoder.updateGyro() 在 Python 里是空操作 —— 陀螺仪已经在 core0 的
# 采样任务里每 5ms 更新一次，不需要调用者再刷新。
#
# 本文件对应 C++ 里这些函数：
#   构造 / setMaxSpeed / normalizeSpeeds / calculateMotorSpeeds / move
#   mecEquations / mecMoveByAngleOpen / mecMoveByAngle / mecMoveByTime
#   rotateToTarget / setTargetYaw / enableGyroCorrection / setCorrectionKp
#   setCorrectionPID / calculateYawCorrection / resetOdom / updateOdom
#   getOdomStraightDist / calibrateMPUQuick
# 巡线类（Mec_alignToLine 等）在下一批补。
import letu, math, time

_PI = 3.14159265358979


def _normalize180(a):
    while a >= 180.0:
        a -= 360.0
    while a < -180.0:
        a += 360.0
    return a


def _constrain(v, lo, hi):
    if v < lo:
        return lo
    if v > hi:
        return hi
    return v


class MecanumWheel:
    # ---- 常量，和 C++ 头文件一致 ----
    DEADZONE = 15
    YAW_DEADZONE = 0.7
    PWM_SCALE = 10.0

    def __init__(self, base=17.5, track=8.0, radius=5.8, maxSpeed=100):
        self.wheelBase = float(base)
        self.wheelTrack = float(track)
        self.wheelRadius = float(radius)   # 原库这个字段存的是“直径”，沿用
        self.MAX_SPEED = 100
        self.setMaxSpeed(maxSpeed)

        self.vx = 0.0
        self.vy = 0.0
        self.wz = 0.0
        self.m1Speed = 0
        self.m2Speed = 0
        self.m3Speed = 0
        self.m4Speed = 0

        # 陀螺仪 PID
        self.targetYaw = 0.0
        self.yawOffset = 0.0
        self.yawError = 0.0
        self.kp = 0.25
        self.ki = 0.01
        self.kd = 0.06
        self.yawIntegral = 0.0
        self.lastYawErr = 0.0
        self.lastGyroSampleT = time.ticks_ms()
        self.isGyroCorrectionEnabled = False
        self.rotCorrectionScale = 1.0

        # 里程计
        self.odomX = 0.0
        self.odomY = 0.0
        self.lastEnc = [0, 0, 0, 0]
        self.lastMotorControlTime = 0

    # ================= 基本设置 =================
    def setMaxSpeed(self, maxSpeed):
        self.MAX_SPEED = maxSpeed if 0 <= maxSpeed <= 100 else 100

    def setTargetYaw(self):
        self.targetYaw = letu.yaw() - self.yawOffset
        self.yawIntegral = 0.0
        self.lastYawErr = 0.0
        self.lastGyroSampleT = time.ticks_ms()

    def setCorrectionKp(self, kpValue):
        self.kp = _constrain(kpValue, 0.01, 2.0)

    def setCorrectionPID(self, kpVal, kiVal, kdVal):
        self.kp = _constrain(kpVal, 0.01, 2.0)
        self.ki = _constrain(kiVal, 0.001, 0.06)
        self.kd = _constrain(kdVal, 0.01, 0.3)

    def enableGyroCorrection(self, enable):
        self.isGyroCorrectionEnabled = bool(enable)

    def calibrateMPUQuick(self, fullCal=False):
        """原头文件有声明、cpp 里没有实现。这里落成“静止重测零偏”（约 500ms 阻塞）。"""
        return letu.gyro_bias_update()

    # ================= 运动学 =================
    def normalizeSpeeds(self):
        a = (abs(self.m1Speed), abs(self.m2Speed), abs(self.m3Speed), abs(self.m4Speed))
        mx = max(a)
        if mx > self.MAX_SPEED:
            s = float(self.MAX_SPEED) / mx
            self.m1Speed = int(round(self.m1Speed * s))
            self.m2Speed = int(round(self.m2Speed * s))
            self.m3Speed = int(round(self.m3Speed * s))
            self.m4Speed = int(round(self.m4Speed * s))

    def calculateYawCorrection(self):
        if not self.isGyroCorrectionEnabled:
            return 0.0
        now = time.ticks_ms()
        dt = time.ticks_diff(now, self.lastGyroSampleT) / 1000.0
        self.lastGyroSampleT = now
        if dt > 0.05:
            dt = 0.02
        if dt < 0.001:
            dt = 0.001

        currentYaw = letu.yaw() - self.yawOffset
        self.yawError = _normalize180(self.targetYaw - currentYaw)

        P = self.kp * self.yawError
        I = 0.0
        if abs(self.yawError) < 2.0:          # 积分分离
            self.yawIntegral += self.yawError * dt
            self.yawIntegral = _constrain(self.yawIntegral, -5.0, 5.0)
            I = self.ki * self.yawIntegral
        D = self.kd * (self.yawError - self.lastYawErr) / dt
        self.lastYawErr = self.yawError

        pidOut = P + I + D
        if abs(pidOut) < 0.1:                 # 输出死区
            pidOut = 0.0

        self.wz = _constrain(pidOut * self.PWM_SCALE * self.rotCorrectionScale, -260.0, 260.0)
        return self.yawError

    def calculateMotorSpeeds(self):
        L = (self.wheelBase + self.wheelTrack) / 2.0
        if self.isGyroCorrectionEnabled:
            self.calculateYawCorrection()

        rotScale = 0.1
        self.m1Speed = self.vy + self.vx + self.wz * L * rotScale
        self.m2Speed = self.vy - self.vx - self.wz * L * rotScale
        self.m3Speed = self.vy - self.vx + self.wz * L * rotScale
        self.m4Speed = self.vy + self.vx - self.wz * L * rotScale
        self.normalizeSpeeds()

    def move(self):
        self.calculateMotorSpeeds()
        letu.motor(1, int(self.m1Speed))
        letu.motor(2, int(self.m2Speed))
        letu.motor(3, int(self.m3Speed))
        letu.motor(4, int(self.m4Speed))

    def mecEquations(self, m_vx, m_vy, m_wz):
        if m_vx == 0 and m_vy == 0 and m_wz == 0:
            self.enableGyroCorrection(False)
            self.vx = self.vy = self.wz = 0.0
            self.m1Speed = self.m2Speed = self.m3Speed = self.m4Speed = 0
            for i in (1, 2, 3, 4):
                letu.motor(i, 0)
            time.sleep_ms(2)
            return

        self.vx = m_vx
        self.vy = m_vy
        self.wz = m_wz
        L = (self.wheelBase + self.wheelTrack) / 2.0
        rotScale = 0.1
        self.m1Speed = self.vy + self.vx + self.wz * L * rotScale
        self.m2Speed = self.vy - self.vx - self.wz * L * rotScale
        self.m3Speed = self.vy - self.vx + self.wz * L * rotScale
        self.m4Speed = self.vy + self.vx - self.wz * L * rotScale
        self.normalizeSpeeds()
        self.move()
        time.sleep_ms(2)

    # ================= 开环：按角度持续走 =================
    def mecMoveByAngleOpen(self, angleDeg, speed, enableIMU):
        angleDeg = math.fmod(angleDeg, 360.0)
        if angleDeg < 0.0:
            angleDeg += 360.0
        rad = angleDeg * _PI / 180.0
        dirX = math.sin(rad)
        dirY = math.cos(rad)

        spd = _constrain(abs(speed), 0.0, float(self.MAX_SPEED))
        if spd < 1.0:
            spd = 1.0

        if enableIMU:
            if not self.isGyroCorrectionEnabled:
                self.enableGyroCorrection(True)
                self.setCorrectionPID(0.25, 0.01, 0.02)
                self.setTargetYaw()
                self.rotCorrectionScale = 1.0
        else:
            self.enableGyroCorrection(False)

        self.vx = dirX * spd
        self.vy = dirY * spd
        self.wz = 0.0
        self.calculateMotorSpeeds()
        letu.motor(1, int(self.m1Speed))
        letu.motor(2, int(self.m2Speed))
        letu.motor(3, int(self.m3Speed))
        letu.motor(4, int(self.m4Speed))

    # ================= 闭环：按角度 + 距离 =================
    def mecMoveByAngle(self, angleDeg, distCm, speed, compScale=1.0,
                       enableIMU=True, enableSlowDown=False):
        angleDeg = math.fmod(angleDeg, 360.0)
        if angleDeg < 0.0:
            angleDeg += 360.0
        rad = angleDeg * _PI / 180.0
        dirX = math.sin(rad)
        dirY = math.cos(rad)

        spd = _constrain(abs(speed), 0.0, float(self.MAX_SPEED))
        if spd < 1.0:
            spd = 1.0

        SLOW_DOWN_CM = 12.0
        MIN_SPD = 18.0

        if enableIMU:
            self.enableGyroCorrection(True)
            self.setCorrectionPID(0.25, 0.01, 0.02)
            self.setTargetYaw()
            self.rotCorrectionScale = 1.0
        else:
            self.enableGyroCorrection(False)

        letu.enc_reset()
        self.resetOdom()
        realTargetDist = distCm * compScale
        slowDist = SLOW_DOWN_CM
        if slowDist > realTargetDist:
            slowDist = realTargetDist

        ctrlTime = time.ticks_ms()
        CTRL_DELAY = 10
        while True:
            # 原库是 continue 空转，这里等价地等到下一个 10ms
            while time.ticks_diff(time.ticks_ms(), ctrlTime) < CTRL_DELAY:
                time.sleep_ms(1)
            ctrlTime = time.ticks_ms()

            self.updateOdom()
            walked = self.getOdomStraightDist()
            if walked >= realTargetDist:
                break

            curSpd = spd
            if enableSlowDown and slowDist > 0.0:
                remain = realTargetDist - walked
                if remain < slowDist:
                    ratio = remain / slowDist
                    curSpd = _constrain(MIN_SPD + (spd - MIN_SPD) * ratio, MIN_SPD, spd)

            self.vx = dirX * curSpd
            self.vy = dirY * curSpd
            self.wz = 0.0
            self.calculateMotorSpeeds()
            letu.motor(1, int(self.m1Speed))
            letu.motor(2, int(self.m2Speed))
            letu.motor(3, int(self.m3Speed))
            letu.motor(4, int(self.m4Speed))

        self.mecEquations(0, 0, 0)

    # ================= 闭环：按角度 + 时间 =================
    def mecMoveByTime(self, angleDeg, runTimeMs, speed, enableIMU=True, enableSlowDown=False):
        angleDeg = math.fmod(angleDeg, 360.0)
        if angleDeg < 0.0:
            angleDeg += 360.0
        rad = angleDeg * _PI / 180.0
        dirX = math.sin(rad)
        dirY = math.cos(rad)

        spd = _constrain(abs(speed), 0.0, float(self.MAX_SPEED))
        if spd < 1.0:
            spd = 1.0

        SLOW_DOWN_MS = 200.0
        MIN_SPD = 20.0

        if enableIMU:
            self.enableGyroCorrection(True)
            self.setCorrectionPID(0.25, 0.01, 0.02)
            self.setTargetYaw()
            self.rotCorrectionScale = 1.0
        else:
            self.enableGyroCorrection(False)

        if runTimeMs < 0.0:
            runTimeMs = 0.0
        startTime = time.ticks_ms()
        targetMs = int(runTimeMs)
        slowMs = SLOW_DOWN_MS
        if slowMs > runTimeMs:
            slowMs = runTimeMs

        while True:
            elapsed = time.ticks_diff(time.ticks_ms(), startTime)
            if elapsed >= targetMs:
                break

            curSpd = spd
            if enableSlowDown and slowMs > 0.0:
                remainMs = targetMs - elapsed
                if remainMs < slowMs:
                    ratio = remainMs / slowMs
                    curSpd = _constrain(MIN_SPD + (spd - MIN_SPD) * ratio, MIN_SPD, spd)

            self.vx = dirX * curSpd
            self.vy = dirY * curSpd
            self.wz = 0.0
            self.calculateMotorSpeeds()
            letu.motor(1, int(self.m1Speed))
            letu.motor(2, int(self.m2Speed))
            letu.motor(3, int(self.m3Speed))
            letu.motor(4, int(self.m4Speed))
            time.sleep_ms(2)

        self.mecEquations(0, 0, 0)

    # ================= 原地转到目标角度 =================
    def rotateToTarget(self, kpVal, kiVal, kdVal, targetAngle):
        self.vx = 0.0
        self.vy = 0.0

        allowError = 2.0
        stableCountThreshold = 25
        stableCount = 0

        rotIntegral = 0.0
        lastRotErr = 0.0
        lastTime = time.ticks_ms()
        deadZone = 0.5
        MIN_BASE_WZ = 10.0

        self.enableGyroCorrection(False)
        yawStart = letu.yaw()
        accumulatedAngle = 0.0
        lastYaw = yawStart
        self.targetYaw = targetAngle

        absTarget = abs(targetAngle)
        if absTarget <= 120.0:
            maxWzLimit = 75.0
        elif absTarget >= 240.0:
            maxWzLimit = 45.0
        else:
            maxWzLimit = 75.0 - (absTarget - 120.0) * (30.0 / 120.0)

        startTime = time.ticks_ms()
        maxRunTime = 5000 + int(absTarget * 25)

        while True:
            if time.ticks_diff(time.ticks_ms(), startTime) > maxRunTime:
                break

            nowYaw = letu.yaw()
            delta = _normalize180(nowYaw - lastYaw)
            accumulatedAngle += delta
            lastYaw = nowYaw

            err = self.targetYaw - accumulatedAngle
            absErr = abs(err)

            now = time.ticks_ms()
            dt = _constrain(time.ticks_diff(now, lastTime) / 1000.0, 0.001, 0.05)
            P = kpVal * err

            if absErr < 30.0:
                rotIntegral += err * dt
                rotIntegral = _constrain(rotIntegral, -60.0, 60.0)
            else:
                rotIntegral = 0.0
            I = kiVal * rotIntegral
            D = kdVal * (err - lastRotErr) / dt
            pidOut = P + I + D

            minWz = 0.0
            if absErr > deadZone:
                minWz = MIN_BASE_WZ if err > 0 else -MIN_BASE_WZ
            self.wz = _constrain(pidOut + minWz, -maxWzLimit, maxWzLimit)

            lastRotErr = err
            lastTime = now

            self.move()
            time.sleep_ms(2)

            if absErr <= allowError:
                stableCount += 1
            else:
                stableCount = 0
            if stableCount > stableCountThreshold:
                break

        self.wz = 0.0
        self.mecEquations(0, 0, 0)
        time.sleep_ms(20)
        self.setTargetYaw()
        self.enableGyroCorrection(True)

    # ================= 里程计 =================
    def resetOdom(self):
        self.odomX = 0.0
        self.odomY = 0.0
        self.lastEnc[0] = 0
        self.lastEnc[1] = 0
        self.lastEnc[2] = 0
        self.lastEnc[3] = 0

    def updateOdom(self):
        m1 = letu.enc(1)
        m2 = letu.enc(2)
        m3 = letu.enc(3)
        m4 = letu.enc(4)

        d1 = m1 - self.lastEnc[0]
        d2 = m2 - self.lastEnc[1]
        d3 = m3 - self.lastEnc[2]
        d4 = m4 - self.lastEnc[3]

        self.lastEnc[0] = m1
        self.lastEnc[1] = m2
        self.lastEnc[2] = m3
        self.lastEnc[3] = m4

        pulsePerRot = float(letu.ENC_PPR)
        wheelCir = _PI * self.wheelRadius       # 原库这里存的就是直径
        pulsePerCm = pulsePerRot / wheelCir

        s1 = d1 / pulsePerCm
        s2 = d2 / pulsePerCm
        s3 = d3 / pulsePerCm
        s4 = d4 / pulsePerCm

        vxBody = (s1 - s2 - s3 + s4) / 4.0
        vyBody = (s1 + s2 + s3 + s4) / 4.0

        yawRad = letu.yaw() * _PI / 180.0
        cosY = math.cos(yawRad)
        sinY = math.sin(yawRad)

        self.odomX += vxBody * cosY - vyBody * sinY
        self.odomY += vxBody * sinY + vyBody * cosY

    def getOdomStraightDist(self):
        return math.sqrt(self.odomX * self.odomX + self.odomY * self.odomY)
