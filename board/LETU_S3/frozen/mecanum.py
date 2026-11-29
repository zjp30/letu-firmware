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
#   Mec_turnStopAtLine / mec_speedChange_byJunction / mec_speedChange_byJunction_Rear
#   mec_linefollower_acc_dec / Mec_alignToLine / Mec_alignToLine_Rear
#   alignVerticalLine / mecAlignSideLine / mec_FollowLineStop
#   mec_FollowLine_DistanceStop / mec_runDistanceLine / mecRotateAroundSide
import letu, math, time, motorrun

_PI = 3.14159265358979


def _fdiv(a, b):
    # C++ 里 0 除 0 得 nan / 除 0 得 inf 不会崩，Python 会抛异常，这里给个兜底
    if b == 0:
        return 0.0
    return float(a) / float(b)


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

    # ===================== 巡线公用小工具 =====================
    def _stop(self):
        self.mecEquations(0, 0, 0)

    def _pulsePerCm(self):
        # wheelRadius 存的是“直径”，所以 π*D 就是轮周长
        return letu.ENC_PPR / (_PI * self.wheelRadius)

    def _avgPulse(self):
        # 四轮脉冲取平均：左右两侧各自平均后再平均（和原库完全一致）
        m1 = letu.enc(1)
        m2 = letu.enc(2)
        m3 = letu.enc(3)
        m4 = letu.enc(4)
        leftAvg = (abs(m1) + abs(m3)) // 2
        rightAvg = (abs(m2) + abs(m4)) // 2
        return (leftAvg + rightAvg) // 2

    def getWalkedCm(self):
        """四轮平均已走距离（cm）。原库只在头文件里声明过这个私有函数。"""
        return self._avgPulse() / self._pulsePerCm()

    # ===================== 转到光电停（转线） =====================
    def Mec_turnStopAtLine(self, passLineStop, direction, lightSensorID, speed, threshold):
        # direction: 1=左转(wz 负)  0=右转(wz 正)
        if direction == 1:
            wz = -1 * speed
        else:
            wz = speed
        try:
            # 1. 先转出初始线，防止调用瞬间传感器正压在线上
            while motorrun.GetLightVal(lightSensorID) < threshold:
                self.mecEquations(0, 0, wz)
            # 2. 在背景上转，等目标线
            while motorrun.GetLightVal(lightSensorID) > threshold:
                self.mecEquations(0, 0, wz)
            # 3. 过线停：压线后低速继续转，转到离开线为止
            if passLineStop:
                over = -15 if direction == 1 else 15
                while motorrun.GetLightVal(lightSensorID) < threshold:
                    self.mecEquations(0, 0, over)
        finally:
            self._stop()

    # ===================== 巡线 + 路口计数 + 距离变速（车头） =====================
    def mec_speedChange_byJunction(self, junctionSign, junctionCountTarget,
                                   speedMin, speedMax, Kp, Kd, Kp_x, Kd_x,
                                   seeyuzhi, useDistSpeed, speedDist, runDistCm):
        self.enableGyroCorrection(False)
        self.targetYaw = 0.0
        self.yawError = 0.0

        baseErr = 0
        errorLast = 0
        err_x_last = 0
        wz = 0.0
        vx = 0.0
        currentSpeed = 0
        Index = 0
        isRunning = True
        junctionCounter = 0
        inJunction = False
        lastJunctionTime = 0
        JUNCTION_MIN_INTERVAL = 100
        ERROR_THRESHOLD = 75
        SPEED_DECAY_FACTOR = 0.3
        MAX_VX = speedMax * 0.35

        pulsePerCm = self._pulsePerCm()
        letu.enc_reset()

        ACC_RATIO = 0.15
        DEC_RATIO = 0.25
        accDistCm = speedDist * ACC_RATIO
        decDistCm = speedDist * DEC_RATIO
        decDistStartCm = speedDist - decDistCm

        try:
            while isRunning and junctionCounter < junctionCountTarget:
                walkedCm = self._avgPulse() / pulsePerCm

                sen0 = motorrun.GetLightVal(0)
                sen1 = motorrun.GetLightVal(1)
                sen2 = motorrun.GetLightVal(2)
                sen3 = motorrun.GetLightVal(3)
                junctionDetection_L = sen3
                junctionDetection_R = sen0
                baseErr = sen2 - sen1

                # Z 轴转向 PD
                Pz = Kp * baseErr
                Dz = Kd * (baseErr - errorLast)
                wz = _constrain(Pz + Dz, -speedMax, speedMax)

                # X 横向 PD
                Px = Kp_x * baseErr
                Dx = Kd_x * (baseErr - err_x_last)
                vx = _constrain(Px + Dx, -MAX_VX, MAX_VX)
                err_x_last = baseErr

                # 距离变速：加速段 15%、匀速段、减速段 25%
                if useDistSpeed:
                    if walkedCm <= accDistCm:
                        currentSpeed = int(speedMin + (speedMax - speedMin)
                                           * _fdiv(walkedCm, accDistCm))
                    elif walkedCm <= decDistStartCm:
                        currentSpeed = speedMax
                    elif walkedCm <= speedDist:
                        currentSpeed = int(speedMax - (speedMax - speedMin)
                                           * _fdiv(walkedCm - decDistStartCm, decDistCm))
                    else:
                        currentSpeed = speedMin
                    currentSpeed = int(_constrain(currentSpeed, speedMin, speedMax))
                else:
                    # 不用距离时：每拍累加 1，慢慢把速度推上去
                    if speedMax > speedMin and Index < speedMax - speedMin:
                        Index += 1
                    currentSpeed = speedMin + Index

                # 偏差越大前进越慢
                errorRatio = _constrain(_fdiv(abs(baseErr), ERROR_THRESHOLD), 0.0, 1.0)
                vy = currentSpeed * (1.0 - errorRatio * SPEED_DECAY_FACTOR)
                vy = _constrain(vy, 15.0, float(speedMax))

                self.mecEquations(vx, vy, wz)

                # 距离变速期间不做路口检测，免得起步时被横向线误触发
                skipJuncCheck = useDistSpeed and (walkedCm < speedDist)
                if not skipJuncCheck:
                    if junctionSign == 1:
                        junctionDetected = (junctionDetection_R < seeyuzhi)
                    elif junctionSign == 4:
                        junctionDetected = (junctionDetection_L < seeyuzhi)
                    elif junctionSign == 14:
                        junctionDetected = (junctionDetection_L < seeyuzhi
                                            and junctionDetection_R < seeyuzhi)
                    elif junctionSign == 104:
                        junctionDetected = (junctionDetection_L < seeyuzhi
                                            or junctionDetection_R < seeyuzhi)
                    else:
                        junctionDetected = False

                    if junctionDetected:
                        if (not inJunction
                                and time.ticks_diff(time.ticks_ms(), lastJunctionTime)
                                > JUNCTION_MIN_INTERVAL):
                            inJunction = True
                            junctionCounter += 1
                            lastJunctionTime = time.ticks_ms()
                            if junctionCounter >= junctionCountTarget:
                                isRunning = False
                    else:
                        inJunction = False

                errorLast = baseErr
                time.sleep_ms(1)

            # 到路口后按固定 PID 再直行 runDistCm（12*30=360° → 正前方向）
            if runDistCm > 0 and junctionCounter >= junctionCountTarget:
                self.mecMoveByAngle(12 * 30.0, runDistCm, 20, 1.14, False, False)
        finally:
            self._stop()

    # ===================== 巡线 + 路口计数（车尾 B 组光电） =====================
    def mec_speedChange_byJunction_Rear(self, junctionSign, junctionCountTarget,
                                        speedMin, speedMax, Kp, Kd, Kp_x, Kd_x,
                                        seeyuzhi, useDistSpeed, speedDist, runDistCm):
        self.enableGyroCorrection(False)
        self.targetYaw = 0.0
        self.yawError = 0.0

        baseErr = 0
        errorLast = 0
        err_x_last = 0
        wz = 0.0
        vx = 0.0
        currentSpeed = 0
        Index = 0
        isRunning = True
        junctionCounter = 0
        inJunction = False
        lastJunctionTime = 0
        JUNCTION_MIN_INTERVAL = 100
        ERROR_THRESHOLD = 75
        SPEED_DECAY_FACTOR = 0.3
        MAX_VX = speedMax * 0.35

        pulsePerCm = self._pulsePerCm()
        letu.enc_reset()

        ACC_RATIO = 0.15
        DEC_RATIO = 0.25
        accDistCm = speedDist * ACC_RATIO
        decDistCm = speedDist * DEC_RATIO
        decDistStartCm = speedDist - decDistCm

        try:
            while isRunning and junctionCounter < junctionCountTarget:
                walkedCm = self._avgPulse() / pulsePerCm

                # 全部走车尾 B 组
                sen0 = motorrun.GetLightVal_B(0)
                sen1 = motorrun.GetLightVal_B(1)
                sen2 = motorrun.GetLightVal_B(2)
                sen3 = motorrun.GetLightVal_B(3)
                junctionDetection_L = sen3
                junctionDetection_R = sen0
                baseErr = sen2 - sen1

                Pz = Kp * baseErr
                Dz = Kd * (baseErr - errorLast)
                wz = _constrain(Pz + Dz, -speedMax, speedMax)

                Px = Kp_x * baseErr
                Dx = Kd_x * (baseErr - err_x_last)
                vx = _constrain(Px + Dx, -MAX_VX, MAX_VX)
                err_x_last = baseErr

                if useDistSpeed:
                    if walkedCm <= accDistCm:
                        currentSpeed = int(speedMin + (speedMax - speedMin)
                                           * _fdiv(walkedCm, accDistCm))
                    elif walkedCm <= decDistStartCm:
                        currentSpeed = speedMax
                    elif walkedCm <= speedDist:
                        currentSpeed = int(speedMax - (speedMax - speedMin)
                                           * _fdiv(walkedCm - decDistStartCm, decDistCm))
                    else:
                        currentSpeed = speedMin
                    currentSpeed = int(_constrain(currentSpeed, speedMin, speedMax))
                else:
                    if speedMax > speedMin and Index < speedMax - speedMin:
                        Index += 1
                    currentSpeed = speedMin + Index

                errorRatio = _constrain(_fdiv(abs(baseErr), ERROR_THRESHOLD), 0.0, 1.0)
                vy = currentSpeed * (1.0 - errorRatio * SPEED_DECAY_FACTOR)
                vy = _constrain(vy, 15.0, float(speedMax))

                # 倒着走：三个量全部取反
                self.mecEquations(-vx, -vy, -wz)

                skipJuncCheck = useDistSpeed and (walkedCm < speedDist)
                if not skipJuncCheck:
                    if junctionSign == 1:
                        junctionDetected = (junctionDetection_R < seeyuzhi)
                    elif junctionSign == 4:
                        junctionDetected = (junctionDetection_L < seeyuzhi)
                    elif junctionSign == 14:
                        junctionDetected = (junctionDetection_L < seeyuzhi
                                            and junctionDetection_R < seeyuzhi)
                    elif junctionSign == 104:
                        junctionDetected = (junctionDetection_L < seeyuzhi
                                            or junctionDetection_R < seeyuzhi)
                    else:
                        junctionDetected = False

                    if junctionDetected:
                        if (not inJunction
                                and time.ticks_diff(time.ticks_ms(), lastJunctionTime)
                                > JUNCTION_MIN_INTERVAL):
                            inJunction = True
                            junctionCounter += 1
                            lastJunctionTime = time.ticks_ms()
                            if junctionCounter >= junctionCountTarget:
                                isRunning = False
                    else:
                        inJunction = False

                errorLast = baseErr
                time.sleep_ms(1)

            if runDistCm > 0 and junctionCounter >= junctionCountTarget:
                # 车尾模式下续走的“正前”是 6*30=180°（相对车头是后退）
                self.mecMoveByAngle(6 * 30.0, runDistCm, 20, 1.14, False, False)
        finally:
            self._stop()

    # ===================== 巡线 + 按距离停（匀加减速） =====================
    def mec_linefollower_acc_dec(self, speedMin, speedMax, Kp, Kd, targetDistCm):
        self.enableGyroCorrection(False)
        self.targetYaw = 0.0
        self.yawError = 0.0

        error = 0
        errorLast = 0
        wz = 0.0
        vy = 0.0
        currentSpeed = 0
        ERROR_THRESHOLD = 75
        SPEED_DECAY_FACTOR = 0.3

        pulsePerCm = self._pulsePerCm()
        targetTotalPulse = int(abs(targetDistCm) * pulsePerCm)
        letu.enc_reset()

        ACC_RATIO = 0.15
        DEC_RATIO = 0.25
        accDistCm = targetDistCm * ACC_RATIO
        decDistCm = targetDistCm * DEC_RATIO
        decDistStartCm = targetDistCm - decDistCm

        try:
            while True:
                avgTotalPulse = self._avgPulse()
                walkedCm = avgTotalPulse / pulsePerCm

                if avgTotalPulse >= targetTotalPulse:
                    break

                leftValue = motorrun.GetLightVal(2)
                rightValue = motorrun.GetLightVal(1)

                error = leftValue - rightValue
                P = Kp * error
                D = Kd * (error - errorLast)
                wz = _constrain(P + D, -speedMax * 0.5, speedMax * 0.5)

                if walkedCm <= accDistCm:
                    currentSpeed = int(speedMin + (speedMax - speedMin)
                                       * _fdiv(walkedCm, accDistCm))
                elif walkedCm <= decDistStartCm:
                    currentSpeed = speedMax
                elif walkedCm <= targetDistCm:
                    currentSpeed = int(speedMax - (speedMax - speedMin)
                                       * _fdiv(walkedCm - decDistStartCm, decDistCm))
                currentSpeed = int(_constrain(currentSpeed, speedMin, speedMax))

                errorRatio = _constrain(_fdiv(abs(error), ERROR_THRESHOLD), 0.0, 1.0)
                vy = currentSpeed * (1.0 - errorRatio * SPEED_DECAY_FACTOR)
                vy = _constrain(vy, 15.0, float(speedMax))

                self.mecEquations(0.0, vy, wz)

                errorLast = error
                time.sleep_ms(0)   # 原库这里用的是 yield()，对应 sleep_ms(0)
        finally:
            self._stop()

    # ===================== 车头对线（左右两个光电都压线） =====================
    def Mec_alignToLine(self, goBack, Kp, Kd, alignErrThresh):
        lastErrL = 0
        lastErrR = 0
        dirSign = -1 if goBack else 1

        threshold = 50
        stableCountNeed = 3
        timeoutMs = 1500

        stableCnt = 0
        startT = time.ticks_ms()

        try:
            while time.ticks_diff(time.ticks_ms(), startT) < timeoutMs:
                L = motorrun.GetLightVal(3)
                R = motorrun.GetLightVal(0)

                errL = L - threshold
                errR = R - threshold

                pdL = errL * Kp + (errL - lastErrL) * Kd
                pdR = errR * Kp + (errR - lastErrR) * Kd

                pdL *= dirSign
                pdR *= dirSign

                # 快到位时降速，防止冲过线
                speedScale = 1.0
                maxAbsErr = max(abs(errL), abs(errR))
                if maxAbsErr < alignErrThresh * 3:
                    speedScale = 0.65
                elif maxAbsErr < alignErrThresh * 6:
                    speedScale = 0.6

                vy = (pdL + pdR) / 2.0 * speedScale
                wz = (pdL - pdR) / 2.0 * speedScale
                vx = 0.0

                vx = _constrain(vx, -60.0, 60.0)
                vy = _constrain(vy, -60.0, 60.0)
                wz = _constrain(wz, -60.0, 60.0)

                self.mecEquations(vx, vy, wz)

                lastErrL = errL
                lastErrR = errR
                time.sleep_ms(1)

                # 达标先停车，停稳后重新确认，连续 3 次才算对齐
                if abs(errL) < alignErrThresh and abs(errR) < alignErrThresh:
                    self.mecEquations(0, 0, 0)
                    time.sleep_ms(15)

                    L = motorrun.GetLightVal(3)
                    R = motorrun.GetLightVal(0)
                    errL = L - threshold
                    errR = R - threshold

                    if abs(errL) < alignErrThresh and abs(errR) < alignErrThresh:
                        stableCnt += 1
                        if stableCnt >= stableCountNeed:
                            break
                    else:
                        stableCnt = 0
                else:
                    stableCnt = 0
        finally:
            self._stop()

    # ===================== 车尾对线（B 组） =====================
    def Mec_alignToLine_Rear(self, goBack, Kp, Kd, alignErrThresh):
        lastErrL = 0
        lastErrR = 0
        dirSign = -1 if goBack else 1

        threshold = 50
        stableCountNeed = 3
        timeoutMs = 1500

        stableCnt = 0
        startT = time.ticks_ms()

        try:
            while time.ticks_diff(time.ticks_ms(), startT) < timeoutMs:
                L = motorrun.GetLightVal_B(0)   # 车尾左
                R = motorrun.GetLightVal_B(3)   # 车尾右

                errL = L - threshold
                errR = R - threshold

                pdL = errL * Kp + (errL - lastErrL) * Kd
                pdR = errR * Kp + (errR - lastErrR) * Kd

                pdL *= dirSign
                pdR *= dirSign

                speedScale = 1.0
                maxAbsErr = max(abs(errL), abs(errR))
                if maxAbsErr < alignErrThresh * 3:
                    speedScale = 0.65
                elif maxAbsErr < alignErrThresh * 6:
                    speedScale = 0.6

                vy = (pdL + pdR) / 2.0 * speedScale
                wz = -(pdL - pdR) / 2.0 * speedScale   # 车尾 wz 与车头相反
                vx = 0.0

                vx = _constrain(vx, -60.0, 60.0)
                vy = _constrain(vy, -60.0, 60.0)
                wz = _constrain(wz, -60.0, 60.0)

                self.mecEquations(vx, vy, wz)

                lastErrL = errL
                lastErrR = errR
                time.sleep_ms(1)

                if abs(errL) < alignErrThresh and abs(errR) < alignErrThresh:
                    self.mecEquations(0, 0, 0)
                    time.sleep_ms(15)

                    L = motorrun.GetLightVal_B(0)
                    R = motorrun.GetLightVal_B(3)
                    errL = L - threshold
                    errR = R - threshold

                    if abs(errL) < alignErrThresh and abs(errR) < alignErrThresh:
                        stableCnt += 1
                        if stableCnt >= stableCountNeed:
                            break
                    else:
                        stableCnt = 0
                else:
                    stableCnt = 0
        finally:
            self._stop()

    # ===================== 车身与竖线平行对齐（车头+车尾一起纠） =====================
    def alignVerticalLine(self, pairSel, Kp, Kd, alignErrThresh):
        lastTurnErr = 0
        threshold = 50
        stableCountNeed = 7
        timeoutMs = 1000
        minTurnPower = 20
        stableCnt = 0
        startT = time.ticks_ms()

        if pairSel == 1:
            chL = 1
            chR = 2
        elif pairSel == 2:
            chL = 2
            chR = 3
        else:
            chL = 0
            chR = 1

        try:
            while time.ticks_diff(time.ticks_ms(), startT) < timeoutMs:
                LA = motorrun.GetLightVal(chL)
                RA = motorrun.GetLightVal(chR)
                LB = motorrun.GetLightVal_B(chL)
                RB = motorrun.GetLightVal_B(chR)

                errLA = LA - threshold
                errRA = RA - threshold
                errLB = LB - threshold
                errRB = RB - threshold

                turnErrA = errLA - errRA            # 车头偏差
                turnErrB = errLB - errRB            # 车尾偏差

                turnErr = int((turnErrA + turnErrB) / 2)   # 横向
                angleErr = turnErrA - turnErrB             # 平行

                pdOut = turnErr * Kp + (turnErr - lastTurnErr) * Kd

                # 最小动力死区补偿
                if pdOut != 0:
                    if 0 < pdOut < minTurnPower:
                        pdOut = minTurnPower
                    elif 0 > pdOut > -minTurnPower:
                        pdOut = -minTurnPower

                vx = -pdOut
                wz = -angleErr * 0.25
                vy = 0.0

                vx = _constrain(vx, -60.0, 60.0)
                wz = _constrain(wz, -30.0, 30.0)
                vy = _constrain(vy, -60.0, 60.0)

                self.mecEquations(vx, vy, wz)

                lastTurnErr = turnErr
                time.sleep_ms(1)

                isAligned = (errLA > alignErrThresh and errRA > alignErrThresh
                             and errLB > alignErrThresh and errRB > alignErrThresh)
                if isAligned:
                    stableCnt += 1
                    if stableCnt >= stableCountNeed:
                        break
                else:
                    stableCnt = 0
        finally:
            self._stop()

    # ===================== 贴边线（单侧一个车头 + 一个车尾光电） =====================
    def mecAlignSideLine(self, dirRight, Kp, Kd, alignErrThresh, pairSel):
        lastErrA = 0
        lastErrB = 0

        threshold = 50
        stableCountNeed = 2
        timeoutMs = 1500
        minMovePower = 10
        stableCnt = 0
        startT = time.ticks_ms()

        if pairSel == 1:
            ch = 1
        elif pairSel == 2:
            ch = 2
        elif pairSel == 3:
            ch = 3
        else:
            ch = 0

        try:
            while time.ticks_diff(time.ticks_ms(), startT) < timeoutMs:
                LA = motorrun.GetLightVal(ch)
                LB = motorrun.GetLightVal_B(ch)

                errA = LA - threshold
                errB = LB - threshold

                pdA = errA * Kp + (errA - lastErrA) * Kd
                pdB = errB * Kp + (errB - lastErrB) * Kd

                if not dirRight:
                    pdA = -pdA
                    pdB = -pdB

                # 平均 = 横向 vx，差值 = 旋转 wz
                vx = (pdA + pdB) / 2.0
                wz = (pdA - pdB) / 2.0
                vy = 0.0

                # 低速死区补偿
                if 0 < abs(vx) < minMovePower:
                    vx = minMovePower if vx > 0 else -minMovePower

                vx = _constrain(vx, -60.0, 60.0)
                wz = _constrain(wz, -30.0, 30.0)

                self.mecEquations(vx, vy, wz)

                lastErrA = errA
                lastErrB = errB
                time.sleep_ms(1)

                if abs(errA) < alignErrThresh and abs(errB) < alignErrThresh:
                    stableCnt += 1
                    if stableCnt >= stableCountNeed:
                        break
                else:
                    stableCnt = 0
        finally:
            self._stop()

    # ===================== 贴边巡线，数到第 N 个路口停 =====================
    def mec_FollowLineStop(self, goForward, Kp, Kd, vySpeed, pairSel,
                           edgeDir, crossChSel, crossFilterNeed):
        lastErrA = 0
        lastErrB = 0
        LA_filt = 0.0
        LB_filt = 0.0
        threshold = 50
        minMovePower = 10.0
        crossFilterCnt = 0
        startT = time.ticks_ms()

        inCross = False
        lastCrossTime = 0
        CROSS_MIN_INTERVAL = 100

        if pairSel == 1:
            ch = 1
        elif pairSel == 2:
            ch = 2
        elif pairSel == 3:
            ch = 3
        else:
            ch = 0

        try:
            while crossFilterCnt < crossFilterNeed:
                LA = motorrun.GetLightVal(ch)
                LB = motorrun.GetLightVal_B(ch)
                # 一阶低通，压住光电跳动
                LA_filt = 0.92 * LA_filt + 0.08 * LA
                LB_filt = 0.92 * LB_filt + 0.08 * LB

                # edgeDir: 右边界 1 / 左边界 -1
                errA = int((LA_filt - threshold) * edgeDir)
                errB = int((LB_filt - threshold) * edgeDir)

                pdA = errA * Kp + (errA - lastErrA) * Kd
                pdB = errB * Kp + (errB - lastErrB) * Kd
                lastErrA = errA
                lastErrB = errB

                K_vx = 0.6
                K_wz = 0.2
                vx = (pdA + pdB) / 2.0 * K_vx
                wz = (pdA - pdB) / 2.0 * K_wz

                vy = vySpeed * (1.0 if goForward else -1.0)

                # 软死区补偿，消除台阶抖动
                if abs(vx) < minMovePower and abs(vx) > 0.01:
                    vx = vx * minMovePower / abs(vx)

                vx = _constrain(vx, -30.0, 30.0)
                wz = _constrain(wz, -15.0, 15.0)
                vy = _constrain(vy, -60.0, 60.0)

                self.mecEquations(vx, vy, wz)

                # 路口检测：crossChSel 0~3 = 车头 A 组，4~7 = 车尾 B 组
                if crossChSel < 4:
                    crossVal = motorrun.GetLightVal(crossChSel)
                else:
                    crossVal = motorrun.GetLightVal_B(crossChSel - 4)

                now = time.ticks_ms()
                junctionDetected = False
                # 启动前 100ms 不认路口，躲开起跑时的第一条线
                if time.ticks_diff(now, startT) >= 100:
                    junctionDetected = (crossVal < threshold)

                if junctionDetected:
                    if not inCross and time.ticks_diff(now, lastCrossTime) > CROSS_MIN_INTERVAL:
                        inCross = True
                        crossFilterCnt += 1
                        lastCrossTime = now
                        if crossFilterCnt >= crossFilterNeed:
                            break
                else:
                    inCross = False

                time.sleep_ms(1)
        finally:
            self._stop()

    # ===================== 贴边巡线，走够距离停 =====================
    def mec_FollowLine_DistanceStop(self, goForward, Kp, Kd, vySpeed, pairSel,
                                    edgeDir, stopCm):
        lastErrA = 0
        lastErrB = 0
        LA_filt = 0.0
        LB_filt = 0.0
        threshold = 50
        minMovePower = 10.0

        pulsePerCm = self._pulsePerCm()
        letu.enc_reset()

        if pairSel == 1:
            ch = 1
        elif pairSel == 2:
            ch = 2
        elif pairSel == 3:
            ch = 3
        else:
            ch = 0

        try:
            while True:
                walkedCm = self._avgPulse() / pulsePerCm
                if walkedCm >= stopCm:
                    break

                LA = motorrun.GetLightVal(ch)
                LB = motorrun.GetLightVal_B(ch)
                LA_filt = 0.92 * LA_filt + 0.08 * LA
                LB_filt = 0.92 * LB_filt + 0.08 * LB

                errA = int((LA_filt - threshold) * edgeDir)
                errB = int((LB_filt - threshold) * edgeDir)

                pdA = errA * Kp + (errA - lastErrA) * Kd
                pdB = errB * Kp + (errB - lastErrB) * Kd
                lastErrA = errA
                lastErrB = errB

                K_vx = 0.6
                K_wz = 0.2
                vx = (pdA + pdB) / 2.0 * K_vx
                wz = (pdA - pdB) / 2.0 * K_wz

                vy = vySpeed * (1.0 if goForward else -1.0)

                if abs(vx) < minMovePower and abs(vx) > 0.01:
                    vx = vx * minMovePower / abs(vx)

                vx = _constrain(vx, -30.0, 30.0)
                wz = _constrain(wz, -15.0, 15.0)
                vy = _constrain(vy, -60.0, 60.0)

                self.mecEquations(vx, vy, wz)
                time.sleep_ms(1)
        finally:
            self._stop()

    # ===================== 按角度走，遇线停 / 过线停，再续走一段 =====================
    def mec_runDistanceLine(self, angleDeg, speed, enableIMU, lineStopMode,
                            pairSel, postRunCm, lineThreshold):
        LINE_THRESHOLD = lineThreshold
        lineTriggered = False

        letu.enc_reset()
        self.resetOdom()
        ctrlTime = time.ticks_ms()
        CTRL_DELAY = 10

        if pairSel == 1:
            ch = 1
        elif pairSel == 2:
            ch = 2
        elif pairSel == 3:
            ch = 3
        else:
            ch = 0

        try:
            while True:
                while time.ticks_diff(time.ticks_ms(), ctrlTime) < CTRL_DELAY:
                    time.sleep_ms(1)
                ctrlTime = time.ticks_ms()

                self.updateOdom()

                if lineStopMode != 0:
                    vF = motorrun.GetLightVal(ch)
                    vR = motorrun.GetLightVal_B(ch)
                    onLine = (vF < LINE_THRESHOLD) or (vR < LINE_THRESHOLD)

                    if lineStopMode == 1:
                        # 遇线即停
                        if onLine:
                            lineTriggered = True
                            break
                    elif lineStopMode == 2:
                        # 过线停：先压上线，再等前轮后轮都离开线
                        if onLine:
                            lineTriggered = True
                        bothOffLine = (vF >= LINE_THRESHOLD) and (vR >= LINE_THRESHOLD)
                        if lineTriggered and bothOffLine:
                            break

                self.mecMoveByAngleOpen(angleDeg, speed, enableIMU)
                time.sleep_ms(0)
        finally:
            self._stop()

        time.sleep_ms(10)

        if postRunCm > 0.05:
            self.mecMoveByAngle(angleDeg, postRunCm, speed, 1.14, enableIMU, False)

    # ===================== 绕一侧原地画弧 =====================
    # side: +1=旋转中心在右侧，-1=左侧
    # speed: 正=车体中心前进，负=后退
    # angleDeg: 只传正数（角度大小）
    def mecRotateAroundSide(self, angleDeg, radius, speed, kp, ki, kd, side, vyK):
        D = self.wheelTrack / 2.0 + abs(radius)
        absAngle = abs(angleDeg)
        if absAngle < 1.0:
            return

        dirSign = 1.0 if speed >= 0 else -1.0
        targetAngle = absAngle * (dirSign * side)

        self.enableGyroCorrection(False)
        startYaw = letu.yaw()
        accumulatedAngle = 0.0
        lastYaw = startYaw

        rotIntegral = 0.0
        lastErr = 0.0
        lastTime = time.ticks_ms()

        spd = _constrain(abs(speed), 0.0, float(self.MAX_SPEED))
        if spd < 1.0:
            spd = 1.0

        startTime = time.ticks_ms()
        maxRunTime = 3000 + int(absAngle * 30)

        allowErr = 2.0

        try:
            while True:
                if time.ticks_diff(time.ticks_ms(), startTime) > maxRunTime:
                    break

                nowYaw = letu.yaw()
                accumulatedAngle += _normalize180(nowYaw - lastYaw)
                lastYaw = nowYaw

                err = targetAngle - accumulatedAngle
                absErr = abs(err)

                now = time.ticks_ms()
                dt = _constrain(time.ticks_diff(now, lastTime) / 1000.0, 0.001, 0.05)
                lastTime = now

                P = kp * err
                if absErr < 30.0:
                    rotIntegral += err * dt
                    rotIntegral = _constrain(rotIntegral, -50.0, 50.0)
                else:
                    rotIntegral = 0.0
                I = ki * rotIntegral
                D_term = kd * (err - lastErr) / dt
                lastErr = err

                pidOut = P + I + D_term
                rotFactor = _constrain(pidOut, -1.0, 1.0)
                if absErr > allowErr and abs(rotFactor) < 0.15:
                    rotFactor = 0.15 if err > 0 else -0.15

                SPEED_K = 0.7

                wz = rotFactor * spd * SPEED_K / D * 10.0
                vy = wz * D * side * vyK

                if abs(wz) < 1.0:
                    vy = 0.0

                if absErr < 10.0:
                    wz *= 0.85
                    vy *= 0.85

                vy = _constrain(vy, -self.MAX_SPEED, self.MAX_SPEED)
                wz = _constrain(wz, -self.MAX_SPEED, self.MAX_SPEED)

                self.mecEquations(0.0, vy, wz)
                time.sleep_ms(2)

                # 到位：立刻停、清积分、停稳后复查一次
                if absErr <= allowErr:
                    rotIntegral = 0.0
                    self.mecEquations(0, 0, 0)
                    time.sleep_ms(30)

                    confirmYaw = letu.yaw()
                    accumulatedAngle += _normalize180(confirmYaw - lastYaw)
                    lastYaw = confirmYaw

                    if abs(targetAngle - accumulatedAngle) <= allowErr * 1.5:
                        break
        finally:
            self._stop()
        self.setTargetYaw()
