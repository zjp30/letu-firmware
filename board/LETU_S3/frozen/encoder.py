# encoder.py —— LetuEncoder 的 Python 版（1:1 对应 LetuEncoder.cpp 的 1558 行）
#
# 硬件层全部走 letu：
#   编码器   letu.enc(1..4) / letu.enc_raw / letu.enc_reset / letu.enc_sign
#   陀螺仪   letu.yaw() / letu.gyro_z() / letu.acc() / letu.temp()
#   电机     letu.run12 或 letu.motor(1..4)
#
# 和原库的两处差异（都只在“原库在这台车上跑不通”的地方）：
#   1) 原库 motorRun12 只驱动 M1/M2（两驱口径）。四轮麦轮车要让 PID 走直线/转向生效，
#      把 SetFourWheel(1) 打开即可，默认 0 = 原库行为。
#   2) encoder.updateGyro() 在 Python 侧是空操作：陀螺仪已经在 core0 每 5ms 更新。
#
# 陀螺仪相关函数（gyroPidStraight / gyroPID_TurnAngle / IMU_StraightControl 等）
# 上电后要先调用一次 encoder.InitGyro()，等价于 Arduino 的 mpu.begin()。
import letu, time, math, machine, follower, motorrun

_PI = 3.14159265358979

_four_wheel = 0
_i2c = None


def InitI2C(freq=400000):
    """拿到 I2C0（SDA=8 / SCL=9，和 OLED 共用）。
    C 层的陀螺仪是借用 Python 这边装好的 I2C 驱动，所以必须有一个活着的对象持有总线，
    否则 gyro_init 会返回 -2（259 = 驱动没装）。"""
    global _i2c
    if _i2c is not None:
        return _i2c
    try:
        _i2c = machine.I2C(0, scl=machine.Pin(9), sda=machine.Pin(8), freq=freq)
    except Exception:
        _i2c = None          # 已经有别的对象（比如 menu.py）占着 I2C0，直接用
    return _i2c


def InitGyro(invert=True, dlpf=0):
    """对应 Arduino 里的 mpu.begin()：0 成功 / -1 whoami 不对 / -2 i2c 不通"""
    InitI2C()
    r = letu.gyro_init(1 if invert else 0, dlpf)
    # core0 的采样任务只在第一次访问编码器/光电时创建，这里主动触发一次，
    # 否则紧接着读 gyro/acc 会拿到空快照（全 0）
    try:
        letu.enc4()
        letu.light4()
    except Exception:
        pass
    time.sleep_ms(20)
    return r


_gyro_ready = False
_gyro_invert = True

_FLIP_FILE = "/gyro_flip.txt"


def gyroFlipped():
    """当前是否倒置安装：读 /gyro_flip.txt，"1" 为倒置。"""
    try:
        f = open(_FLIP_FILE)
        v = f.read().strip() == "1"
        f.close()
        return v
    except Exception:
        return False


def setGyroFlip(flipped):
    """设置倒置：写 flash 并立刻改方向、清偏航。屏幕菜单和程序共用这个文件。"""
    global _gyro_invert
    _gyro_invert = bool(flipped)
    try:
        f = open(_FLIP_FILE, "w")
        f.write("1" if flipped else "0")
        f.close()
    except Exception:
        pass
    try:
        letu.gyro_invert(0 if flipped else 1)
    except Exception:
        pass
    try:
        letu.yaw_reset(0.0)
    except Exception:
        pass
    return True



def ensureGyro(invert=None):
    """惰性初始化（Mixly 里"陀螺仪倒置/校准/偏航归零"三块共用）。
    第一次调用做 InitI2C + InitGyro（含约 0.5s 静止零偏标定），之后只改方向；
    invert 传 True/False 时同时设置倒置方向。返回 0 成功。"""
    global _gyro_ready, _gyro_invert
    if invert is not None:
        _gyro_invert = bool(invert)
        try:
            letu.gyro_invert(1 if _gyro_invert else 0)
        except Exception:
            pass
    if _gyro_ready:
        return 0
    r = InitGyro(_gyro_invert)
    _gyro_ready = (r == 0)
    return r


def calibGyro():
    """陀螺仪零偏校准：小车必须静止，约 0.5s 阻塞。返回 0 成功。"""
    r = ensureGyro()
    if r != 0:
        return r
    try:
        letu.gyro_bias_update()
    except Exception:
        pass
    return r


def resetYaw():
    """偏航角归零：把当前朝向记作 0°。"""
    ensureGyro()
    letu.yaw_reset(0.0)


def SetFourWheel(on):
    """0=原库行为(只驱动 M1/M2)；1=四轮同驱（麦轮车用）"""
    global _four_wheel
    _four_wheel = 1 if on else 0
    return _four_wheel


def GetFourWheel():
    return _four_wheel


def _run12(l, r):
    """(左, 右) 逻辑速度 → 四路电机，四路一律同号。
    这台车 M2/M4 的方向位已由 motorrun 默认设为反向（1,0,1,0），物理上四轮同向；
    若现场电机装反了，调 motorrun.setMotorDirection(2, 0/1) 即可，不用改这里。"""
    l = int(l)
    r = int(r)
    letu.motor(1, l)
    letu.motor(2, r)
    if _four_wheel:
        letu.motor(3, l)
        letu.motor(4, r)


def _constrain(v, lo, hi):
    if v < lo:
        return lo
    if v > hi:
        return hi
    return v


def _idiv(a, b):
    """C++ 的整数除法：向 0 截断（Python 的 // 是向下取整，负数会不一样）"""
    if b == 0:
        return 0
    return int(a / b)


def normalizeAngle180(a):
    while a >= 180.0:
        a -= 360.0
    while a < -180.0:
        a += 360.0
    return a


def normalizeAngle360(a):
    while a >= 360.0:
        a -= 360.0
    while a < 0.0:
        a += 360.0
    return a


def smoothStep(x):
    if x <= 0.0:
        return 0.0
    if x >= 1.0:
        return 1.0
    return x * x * (3.0 - 2.0 * x)


class LetuEncoder:
    ENCODER_PINS = ((13, 14), (15, 16), (36, 35), (40, 39))

    def __init__(self, wheelDiameter=5.6, encoderPerRotation=1040.0, wheelbase=16.5):
        self.wheelDiameter = float(wheelDiameter)
        self.encoderPerRotation = float(encoderPerRotation)
        self.wheelbase = float(wheelbase)
        self.encoderSwapAB = [True, False, True, False]
        self.gyroZInvert = True
        # 与 motorrun 里的底盘镜像补偿保持一致（M2/M4 已翻过符号）
        self._sign = [1, -1, 1, -1]

        # EncoderPID_StraightControl 的 static 变量
        self._sc_errLast = 0
        self._sc_I = 0
        # IMU_StraightControl 的 static 变量
        self._imu_needReset = True
        self._imu_lastCtrl = 0
        self._imu_lastDt = 0
        self._imu_filterYaw = 0.0
        self._imu_targetYaw = 0.0
        self._imu_errLast = 0.0
        self._imu_I = 0.0
        # ultraObstacleCnt 的 static 变量
        self._us_trig = 0
        self._us_echo = 0
        self._us_distTh = 0.0
        self._us_interval = 0
        self._us_active = False
        self._us_count = 0
        self._us_lastCount = 0
        self._us_lastSeen = 0

        # 关键：M2/M4 电机是反向装的，编码计数也必须跟着翻，否则前进时
        # 2、4 号编码器读数是负的，同步误差 c1-c2 直接爆掉，表现就是直线
        # 只有一个轮子转（原地转用 c1+c2，两轮反向转时正好能对上，所以看着正常）。
        try:
            for _i in range(4):
                letu.enc_sign(_i + 1, self._sign[_i])
        except Exception:
            pass

    # ==================== 编码器 ====================
    def initEncoders(self):
        # C 层在第一次 letu.enc() 时已经把 PCNT 装好，这里只做清零
        letu.enc_reset()

    def resetEncoders(self):
        letu.enc_reset()

    def getenc_count(self, id):
        return letu.enc(id)

    def getRawCount(self, id):
        return letu.enc_raw(id)

    def disableEncoders(self):
        pass

    def enableEncoders(self):
        pass

    def getEncoderPerRot(self):
        return self.encoderPerRotation

    def toggleEncoderSwapABAll(self):
        # 原库是翻转 ESP32Encoder 的 A/B 接法（等价于把计数方向取反）
        for i in range(4):
            self.encoderSwapAB[i] = not self.encoderSwapAB[i]
            self._sign[i] = -self._sign[i]
            letu.enc_sign(i + 1, self._sign[i])

    # ==================== 硬件参数 ====================
    def setWheelDiameter(self, d):
        self.wheelDiameter = float(d)

    def setEncoderPerRotation(self, c):
        self.encoderPerRotation = float(c)

    def setWheelbase(self, b):
        self.wheelbase = float(b)

    # ==================== 陀螺仪 ====================
    def setGyroZInvert(self, invert):
        self.gyroZInvert = bool(invert)
        # 取反动作在 C 层做（s_gz_inv），Python 侧不再重复取反
        letu.gyro_invert(1 if invert else 0)

    def updateGyro(self):
        # 空操作：core0 采样任务每 5ms 更新一次
        pass

    def getGyroAngleX(self):
        return 0.0

    def getGyroAngleY(self):
        return 0.0

    def getGyroAngleZ(self):
        return letu.yaw()

    def getGyroRateZ(self):
        return letu.gyro_z()

    def getAccX(self):
        a = letu.acc()
        return a[0]

    def getAccY(self):
        a = letu.acc()
        return a[1]

    def getAccZ(self):
        a = letu.acc()
        return a[2]

    def getTemperature(self):
        return letu.temp()

    # ==================== 单电机转到目标编码数 ====================
    def EncMotorRunAngle(self, motorNo, KP, maxSpd, targetCount):
        """按编码器计数走：targetCount 就是编码数，不是角度。
        一圈 1040 编码，想转半圈给 520；正数正向、负数反向。

        到位分两段，避免在目标附近来回磨（抖动）：
          1) 离目标 FIX_BAND（24 编码≈8°）以外：正常闭环，按 KP 给速度；
          2) 进 FIX_BAND 以内：停稳复测，再走 30ms 短脉冲，最多修 3 次；
             误差落进 STOP_BAND（6 编码≈2°）立即收手。到位后的修正时间很短。
        """
        self.resetEncoders()
        time.sleep_us(100)

        MIN_SPEED = 12
        CTRL_INTERVAL = 10
        STOP_BAND = 6                 # 死区：±6 编码（≈2°）算到位
        FIX_BAND = 24                 # 进短脉冲收尾的窗口
        FIX_SPD = 14                  # 收尾脉冲速度
        FIX_MS = 30                   # 单次脉冲时长
        FIX_MAX = 3                   # 最多修 3 次
        SETTLE_MS = 60                # 停稳等惯性过去再复测
        STUCK_LIMIT = 50

        targetPulse = int(targetCount)
        startEnc = self.getenc_count(motorNo)
        lastTime = time.ticks_ms()

        lastEncValue = startEnc
        stuckCount = 0

        try:
            while True:
                if time.ticks_diff(time.ticks_ms(), lastTime) < CTRL_INTERVAL:
                    time.sleep_ms(0)
                    continue
                lastTime = time.ticks_ms()

                currEnc = self.getenc_count(motorNo)
                nowPulse = currEnc - startEnc
                pulseErr = targetPulse - nowPulse

                if currEnc == lastEncValue:
                    stuckCount += 1
                    if stuckCount >= STUCK_LIMIT:
                        break
                else:
                    stuckCount = 0
                lastEncValue = currEnc

                # —— 收尾段：短脉冲修，修几次就放手 ——
                if abs(pulseErr) <= FIX_BAND:
                    motorrun.motorControl(motorNo, 0)
                    time.sleep_ms(SETTLE_MS)
                    pulseErr = targetPulse - (self.getenc_count(motorNo) - startEnc)
                    n = 0
                    while abs(pulseErr) > STOP_BAND and n < FIX_MAX:
                        motorrun.motorControl(motorNo, FIX_SPD if pulseErr > 0 else -FIX_SPD)
                        time.sleep_ms(FIX_MS)
                        motorrun.motorControl(motorNo, 0)
                        time.sleep_ms(SETTLE_MS)
                        pulseErr = targetPulse - (self.getenc_count(motorNo) - startEnc)
                        n += 1
                    break

                progress = abs(nowPulse) / (abs(targetPulse) + 1.0)
                factor = 1.0
                if progress < 0.2:
                    factor = 0.3 + 0.7 * (progress / 0.2)
                elif progress > 0.8:
                    factor = 0.3 + 0.7 * ((1.0 - progress) / 0.2)

                spd = int(KP * pulseErr)
                spd = int(_constrain(spd, -maxSpd, maxSpd))

                limitSpd = _constrain(abs(spd), MIN_SPEED * factor, maxSpd * factor)
                limitSpd = _constrain(limitSpd, 0, maxSpd)
                spd = limitSpd if spd > 0 else -limitSpd

                motorrun.motorControl(motorNo, int(spd))
        finally:
            motorrun.motorControl(motorNo, 0)

    # ==================== 按周长算的转体角度 ====================
    def EncoderPID_TurnAngle(self, KP, maxSpeed, angle):
        self.resetEncoders()
        time.sleep_us(100)

        MIN = 12
        MAX = 100
        cmPerEnc = (self.wheelDiameter * _PI) / self.encoderPerRotation
        realAngle = angle
        if angle > 0:
            realAngle = angle * 1.0
        target = int(abs((self.wheelbase * _PI * realAngle / 360.0) / cmPerEnc))
        if target < 1:
            _run12(0, 0)
            return

        cw = angle > 0
        maxSpeed = int(_constrain(maxSpeed, MIN, MAX))
        acc = target * 0.2
        dec = target * 0.35
        s1 = self.getenc_count(1)
        s2 = self.getenc_count(2)
        e = 0.0
        i = 0.0
        d = 0.0
        last = 0.0

        try:
            while _idiv(abs(self.getenc_count(1) - s1) + abs(self.getenc_count(2) - s2), 2) < target:
                cur1 = self.getenc_count(1) - s1
                cur2 = self.getenc_count(2) - s2
                travel = _idiv(abs(cur1) + abs(cur2), 2)
                speed = MIN

                if travel < acc:
                    x = float(travel) / acc
                    speed = MIN + (maxSpeed - MIN) * smoothStep(x)
                elif travel < target - dec:
                    speed = maxSpeed
                else:
                    x = float(target - travel) / dec
                    speed = MIN + (maxSpeed - MIN) * smoothStep(x)

                speed = int(_constrain(speed, MIN, MAX))

                e = cur1 + cur2
                i = _constrain(i + e * 0.002, -1.0, 1.0)
                d = e - last
                last = e
                corr = _constrain(KP * e + 0.3 * i + 0.02 * d, -4.0, 4.0)

                L = speed if cw else -speed
                R = -speed if cw else speed
                _run12(L - corr, R + corr)
                time.sleep_ms(1)

            # 到位后的收敛：两轮差速微调，200ms 内不再需要动就收工
            KPA = 1.5
            stableT = 0
            while True:
                cur1 = self.getenc_count(1) - s1
                cur2 = self.getenc_count(2) - s2
                travel = _idiv(abs(cur1) + abs(cur2), 2)
                err = travel - target

                fix = _constrain(err * KPA, -15.0, 15.0)

                if abs(err) <= 4:
                    if time.ticks_diff(time.ticks_ms(), stableT) > 200:
                        break
                    if stableT == 0:
                        stableT = time.ticks_ms()
                    _run12(0, 0)
                else:
                    stableT = 0
                    L = fix if cw else -fix
                    R = -fix if cw else fix
                    _run12(L, R)
                time.sleep_ms(2)
        finally:
            _run12(0, 0)

    # ==================== 编码器同步直行 ====================
    def driveStraight(self, forward, minSpeed, maxSpeed, syncKp, syncKi, syncKd, distance):
        self.resetEncoders()
        time.sleep_us(500)

        MAX_SPEED_LIMIT = 100
        CM_PER_ENCODER = (self.wheelDiameter * _PI) / self.encoderPerRotation
        targetEncoder = int(abs(distance / CM_PER_ENCODER))
        if targetEncoder <= 0:
            _run12(0, 0)
            return

        KP_START = 0.5
        KP_RUN = 1.0
        KP_STOP = 0.6
        sync_error = 0.0
        sync_errorLast = 0.0
        sync_integral = 0.0
        I_LIMIT = 20.0
        deadBand = 2.0

        startEnc1 = self.getenc_count(1)
        startEnc2 = self.getenc_count(2)
        encoderTraveledAbs = 0.0
        CONTROL_INTERVAL = 5
        lastTime = 0

        maxSpeedActual = _constrain(maxSpeed, minSpeed, MAX_SPEED_LIMIT)
        accEnc = targetEncoder * 0.2
        decEnc = targetEncoder * 0.3

        try:
            while encoderTraveledAbs < targetEncoder:
                now = time.ticks_ms()
                if time.ticks_diff(now, lastTime) < CONTROL_INTERVAL:
                    time.sleep_ms(0)
                    continue
                dt = time.ticks_diff(now, lastTime) / 1000.0
                lastTime = now

                currentEnc1 = self.getenc_count(1) - startEnc1
                currentEnc2 = self.getenc_count(2) - startEnc2

                rawTraveled = (float(currentEnc1) + currentEnc2) / 2.0
                encoderTraveledAbs = abs(rawTraveled)

                remain = int(targetEncoder - encoderTraveledAbs)
                if encoderTraveledAbs < accEnc:
                    t = encoderTraveledAbs / accEnc
                    curve = (1.0 - math.cos(t * _PI)) / 2.0
                    currentSpeed = minSpeed + (maxSpeedActual - minSpeed) * curve
                elif encoderTraveledAbs > targetEncoder - decEnc:
                    t = remain / decEnc
                    curve = (1.0 - math.cos(t * _PI)) / 2.0
                    currentSpeed = minSpeed + (maxSpeedActual - minSpeed) * curve
                else:
                    currentSpeed = maxSpeedActual
                currentSpeed = int(_constrain(currentSpeed, minSpeed, MAX_SPEED_LIMIT))

                if encoderTraveledAbs < accEnc:
                    kp = syncKp * KP_START
                elif encoderTraveledAbs > targetEncoder - decEnc:
                    kp = syncKp * KP_STOP
                else:
                    kp = syncKp * KP_RUN

                sync_error = currentEnc1 - currentEnc2
                D = (sync_error - sync_errorLast) / dt

                raw_correction = kp * sync_error + syncKi * sync_integral + syncKd * D
                # 抗积分饱和：输出没饱和且误差超过死区才积分
                if abs(raw_correction) < 30.0 and abs(sync_error) > deadBand:
                    sync_integral = _constrain(sync_integral + sync_error, -I_LIMIT, I_LIMIT)

                # 差速限幅：最多吃掉当前速度的 45%。
                # 以前是直接 clamp 到 ±30，起步时两轮编码差几十个数就让 correction 打满，
                # 慢的那一侧被压成 0 甚至负数，看起来就是“只有一个轮子在转”。
                corr_lim = max(4.0, currentSpeed * 0.45)
                correction = _constrain(raw_correction, -corr_lim, corr_lim)
                sync_errorLast = sync_error

                if forward:
                    L = currentSpeed - correction
                    R = currentSpeed + correction
                    floor = minSpeed * 0.4
                    L = _constrain(L, floor, MAX_SPEED_LIMIT)
                    R = _constrain(R, floor, MAX_SPEED_LIMIT)
                else:
                    L = -currentSpeed - correction
                    R = -currentSpeed + correction
                    ceil = -minSpeed * 0.4
                    L = _constrain(L, -MAX_SPEED_LIMIT, ceil)
                    R = _constrain(R, -MAX_SPEED_LIMIT, ceil)

                _run12(L, R)
        finally:
            _run12(0, 0)

    # ==================== 编码器直行 + 数路口 ====================
    def EncoderPID_move_Straightline_seeline(self, forward, junctionCountTarget,
                                             speedMin, speedMax, Kp, Ki, Kd,
                                             lightID, daOrxiao, seeyuzhi, distance):
        self.resetEncoders()
        time.sleep_us(100)

        MAX_SPEED_LIMIT = 100
        ACCEL_STEPS = 30
        I_LIMIT = 10
        JUNCTION_MIN_INTERVAL = 150

        currentSpeed = speedMin
        enc_error = 0
        enc_errorLast = 0
        enc_DIR = 0.0
        enc_I = 0
        isRunning = True
        accelCount = 0

        startEnc1 = self.getenc_count(1)
        startEnc2 = self.getenc_count(2)
        encoderTraveled = 0.0

        junctionCounter = 0
        inJunction = False
        lastJunctionTime = 0

        maxSpeedActual = _constrain(speedMax, speedMin, MAX_SPEED_LIMIT)

        try:
            while isRunning and junctionCounter < junctionCountTarget:
                currentTime = time.ticks_ms()

                currentEnc1 = self.getenc_count(1) - startEnc1
                currentEnc2 = self.getenc_count(2) - startEnc2
                encoderTraveled = abs((currentEnc1 + currentEnc2) / 2.0)

                lightValue = motorrun.GetLightVal(lightID)
                junctionDetected = (lightValue > seeyuzhi) if daOrxiao else (lightValue < seeyuzhi)

                if junctionDetected:
                    if (not inJunction
                            and time.ticks_diff(currentTime, lastJunctionTime) > JUNCTION_MIN_INTERVAL):
                        inJunction = True
                        junctionCounter += 1
                        lastJunctionTime = currentTime
                        if junctionCounter >= junctionCountTarget:
                            isRunning = False
                else:
                    inJunction = False

                if accelCount < ACCEL_STEPS:
                    accelCount += 1
                    # 原库这里是整数运算：括号内先整除
                    currentSpeed = speedMin + (maxSpeedActual - speedMin) * accelCount // ACCEL_STEPS
                    currentSpeed = int(_constrain(currentSpeed, speedMin, maxSpeedActual))
                else:
                    currentSpeed = maxSpeedActual

                enc_error = currentEnc1 - currentEnc2

                if abs(enc_error) < 2:
                    enc_error = 0
                    enc_I = 0

                enc_I = int(_constrain(enc_I + enc_error, -I_LIMIT, I_LIMIT))
                enc_D = enc_error - enc_errorLast
                enc_DIR = Kp * enc_error + Ki * enc_I + Kd * enc_D
                enc_DIR = _constrain(enc_DIR, -25.0, 25.0)
                enc_errorLast = enc_error

                if forward:
                    leftSpeed = currentSpeed - enc_DIR
                    rightSpeed = currentSpeed + enc_DIR
                else:
                    leftSpeed = -currentSpeed - enc_DIR
                    rightSpeed = -currentSpeed + enc_DIR

                leftSpeed = _constrain(leftSpeed, -MAX_SPEED_LIMIT, MAX_SPEED_LIMIT)
                rightSpeed = _constrain(rightSpeed, -MAX_SPEED_LIMIT, MAX_SPEED_LIMIT)

                _run12(leftSpeed, rightSpeed)
                time.sleep_ms(5)

            if distance > 0 and junctionCounter >= junctionCountTarget:
                self.driveStraight(forward, speedMin, speedMin, 0.5, 0.006, 0.01, distance)
        finally:
            _run12(0, 0)

    # ==================== 编码器差速锁直行（由主循环反复调用） ====================
    def EncoderPID_StraightControl(self, forward, targetSpeed, Kp, Ki, Kd):
        # 原库这里是 static 变量，跨调用保留 -> 落到实例属性
        I_LIMIT = 80
        targetSpeed = int(_constrain(targetSpeed, 0, 100))

        e1 = letu.enc(1)
        e2 = letu.enc(2)
        enc_error = (e1 - e2) if forward else (e2 - e1)

        enc_P = enc_error
        self._sc_I = int(_constrain(self._sc_I + enc_error, -I_LIMIT, I_LIMIT))
        enc_D = enc_error - self._sc_errLast
        self._sc_errLast = enc_error
        enc_DIR = int(Kp * enc_P + Ki * self._sc_I + Kd * enc_D)

        if forward:
            leftSpeed = targetSpeed - enc_DIR
            rightSpeed = targetSpeed + enc_DIR
        else:
            leftSpeed = -(targetSpeed + enc_DIR)
            rightSpeed = -(targetSpeed - enc_DIR)

        _run12(leftSpeed, rightSpeed)
        time.sleep_ms(2)

    # ==================== 双光电巡线（编码器算距离） ====================
    def linefollower_twolight_byEncoder(self, speedMin, speedMax, Kp, Ki, Kd, distance):
        CM_PER_ENCODER = (self.wheelDiameter * _PI) / self.encoderPerRotation
        targetEncoder = int(abs(distance / CM_PER_ENCODER))
        if targetEncoder < 1:
            targetEncoder = 1

        error = 0
        errorLast = 0
        DIR = 0.0
        I = 0
        addspeed = 0

        startEnc1 = self.getenc_count(1)
        startEnc2 = self.getenc_count(2)
        encoderTraveled = 0

        ACCEL_RATIO = 0.25
        DECEL_RATIO = 0.25
        ACCEL_ENCODER = int(targetEncoder * ACCEL_RATIO)
        DECEL_START_ENCODER = int(targetEncoder * (1 - DECEL_RATIO))
        white = (follower.GetLineMode() != follower.LINE_BLACK)

        try:
            while encoderTraveled < targetEncoder:
                leftValue = motorrun.GetLightVal(2)
                rightValue = motorrun.GetLightVal(1)

                if not white:
                    error = leftValue - rightValue
                else:
                    error = rightValue - leftValue

                I = int(_constrain(I + error, -1000, 1000))
                D = error - errorLast
                DIR = Kp * error + (Ki * I + Kd * D)
                DIR = _constrain(DIR, -35.0, 35.0)
                errorLast = error

                if encoderTraveled <= ACCEL_ENCODER:
                    t = float(encoderTraveled) / (ACCEL_ENCODER if ACCEL_ENCODER else 1)
                    speedRatio = smoothStep(t)
                elif encoderTraveled >= DECEL_START_ENCODER:
                    span = targetEncoder - DECEL_START_ENCODER
                    t = 1.0 - float(encoderTraveled - DECEL_START_ENCODER) / (span if span else 1)
                    speedRatio = smoothStep(t)
                else:
                    speedRatio = 1.0

                addspeed = int(speedMin + (speedMax - speedMin) * speedRatio)
                addspeed = int(_constrain(addspeed, speedMin, speedMax))

                currentEnc1 = self.getenc_count(1) - startEnc1
                currentEnc2 = self.getenc_count(2) - startEnc2

                _run12(addspeed + DIR, addspeed - DIR)
                time.sleep_ms(1)

                encoderTraveled = _idiv(currentEnc1 + currentEnc2, 2)
        finally:
            _run12(0, 0)

    # ==================== 陀螺仪转向（原地） ====================
    def gyroPID_TurnAngle(self, Kp, Ki, Kd, maxTurnRate, targetAngle):
        TAR_SPEED_GAIN = 0.95
        RATE_ERR_GAIN = 0.08
        MIN_TURN_RATE = 10.0
        MAX_RUN_TIME = 8000
        UPDATE_INTERVAL = 20
        ANGLE_THRESHOLD = 1.5
        MAX_PWM = 100
        FILTER_ALPHA = 0.2
        STABLE_MS = 50
        ANG_INT_LIMIT = 60.0

        stableLock = False
        stableStartTick = 0

        self.updateGyro()
        startAngleZ = self.getGyroAngleZ()
        targetAngleReal = targetAngle * 1.0
        if abs(targetAngleReal) < 0.01:
            _run12(0, 0)
            return

        maxTurnRate = abs(maxTurnRate)
        lastAngleErr = 0.0
        angleIntegral = 0.0
        lastRateErr = 0.0
        lastCtrlTick = time.ticks_ms()
        funcStartTick = time.ticks_ms()
        filterGyroZ = 0.0

        try:
            while True:
                if time.ticks_diff(time.ticks_ms(), funcStartTick) > MAX_RUN_TIME:
                    break

                nowTick = time.ticks_ms()
                if time.ticks_diff(nowTick, lastCtrlTick) < UPDATE_INTERVAL:
                    time.sleep_ms(0)
                    continue

                dt = time.ticks_diff(nowTick, lastCtrlTick) / 1000.0
                lastCtrlTick = nowTick

                rawGyroRate = self.getGyroRateZ()
                filterGyroZ = FILTER_ALPHA * rawGyroRate + (1 - FILTER_ALPHA) * filterGyroZ
                currRateZ = filterGyroZ
                currAngleZ = self.getGyroAngleZ() - startAngleZ

                angleErr = targetAngleReal - currAngleZ
                angleIntegral += angleErr * dt
                angleIntegral = _constrain(angleIntegral, -ANG_INT_LIMIT, ANG_INT_LIMIT)
                angleDeriv = (angleErr - lastAngleErr) / dt
                targetGyroRate = Kp * angleErr + Ki * angleIntegral + Kd * angleDeriv
                targetGyroRate = _constrain(targetGyroRate, -maxTurnRate, maxTurnRate)

                if targetAngleReal > 0:
                    if targetGyroRate < MIN_TURN_RATE and angleErr > 0:
                        targetGyroRate = MIN_TURN_RATE
                else:
                    if targetGyroRate > -MIN_TURN_RATE and angleErr < 0:
                        targetGyroRate = -MIN_TURN_RATE

                lastAngleErr = angleErr

                rateErr = targetGyroRate - currRateZ
                pwmRaw = targetGyroRate * TAR_SPEED_GAIN + rateErr * RATE_ERR_GAIN
                basePwm = int(_constrain(int(pwmRaw), -MAX_PWM, MAX_PWM))
                lastRateErr = rateErr

                finalPwm = basePwm
                _run12(finalPwm, -finalPwm)

                if abs(angleErr) <= ANGLE_THRESHOLD:
                    if not stableLock:
                        stableLock = True
                        stableStartTick = time.ticks_ms()
                        angleIntegral = 0.0
                    else:
                        if time.ticks_diff(time.ticks_ms(), stableStartTick) >= STABLE_MS:
                            break
                else:
                    stableLock = False
        finally:
            _run12(0, 0)
            time.sleep_ms(50)

    # ==================== 陀螺仪转向（定一侧轮） ====================
    def gyroPID_TurnAngleWheel(self, Kp, Ki, Kd, maxTurnRate, targetAngle, wheelSide):
        TAR_SPEED_GAIN = 0.95
        RATE_ERR_GAIN = 0.08
        MIN_TURN_RATE = 10.0
        MAX_RUN_TIME = 8000
        UPDATE_INTERVAL = 20
        ANGLE_THRESHOLD = 1.5
        MAX_PWM = 100
        FILTER_ALPHA = 0.2
        STABLE_MS = 50
        ANG_INT_LIMIT = 60.0

        stableLock = False
        stableStartTick = 0

        self.updateGyro()
        startAngleZ = self.getGyroAngleZ()
        targetAngleReal = targetAngle * 1.0
        if abs(targetAngleReal) < 0.01:
            _run12(0, 0)
            return

        maxTurnRate = abs(maxTurnRate)
        lastAngleErr = 0.0
        angleIntegral = 0.0
        lastCtrlTick = time.ticks_ms()
        funcStartTick = time.ticks_ms()
        filterGyroZ = 0.0

        try:
            while True:
                if time.ticks_diff(time.ticks_ms(), funcStartTick) > MAX_RUN_TIME:
                    break

                nowTick = time.ticks_ms()
                if time.ticks_diff(nowTick, lastCtrlTick) < UPDATE_INTERVAL:
                    time.sleep_ms(0)
                    continue

                dt = time.ticks_diff(nowTick, lastCtrlTick) / 1000.0
                lastCtrlTick = nowTick

                rawGyroRate = self.getGyroRateZ()
                filterGyroZ = FILTER_ALPHA * rawGyroRate + (1 - FILTER_ALPHA) * filterGyroZ
                currRateZ = filterGyroZ
                currAngleZ = self.getGyroAngleZ() - startAngleZ

                angleErr = targetAngleReal - currAngleZ
                angleIntegral += angleErr * dt
                angleIntegral = _constrain(angleIntegral, -ANG_INT_LIMIT, ANG_INT_LIMIT)
                angleDeriv = (angleErr - lastAngleErr) / dt
                targetGyroRate = Kp * angleErr + Ki * angleIntegral + Kd * angleDeriv
                targetGyroRate = _constrain(targetGyroRate, -maxTurnRate, maxTurnRate)

                if targetAngleReal > 0:
                    if targetGyroRate < MIN_TURN_RATE and angleErr > 0:
                        targetGyroRate = MIN_TURN_RATE
                else:
                    if targetGyroRate > -MIN_TURN_RATE and angleErr < 0:
                        targetGyroRate = -MIN_TURN_RATE

                lastAngleErr = angleErr

                rateErr = targetGyroRate - currRateZ
                pwmRaw = targetGyroRate * TAR_SPEED_GAIN + rateErr * RATE_ERR_GAIN
                basePwm = int(_constrain(int(pwmRaw), -MAX_PWM, MAX_PWM))

                finalPwm = basePwm
                if wheelSide == 0:
                    _run12(0, -finalPwm)      # 定左轮：左不动，右转
                else:
                    _run12(finalPwm, 0)       # 定右轮：右不动，左转

                if abs(angleErr) <= ANGLE_THRESHOLD:
                    if not stableLock:
                        stableLock = True
                        stableStartTick = time.ticks_ms()
                        angleIntegral = 0.0
                    else:
                        if time.ticks_diff(time.ticks_ms(), stableStartTick) >= STABLE_MS:
                            break
                else:
                    stableLock = False
        finally:
            _run12(0, 0)
            time.sleep_ms(50)

    # ==================== 陀螺仪锁航向直行 ====================
    def gyroPidStraight(self, forward, minSpeed, maxSpeed, Kp, Ki, Kd, distance):
        MAX_SPEED_LIMIT = 100
        CONTROL_INTERVAL = 5
        ACCEL_RATIO = 0.25
        DECEL_RATIO = 0.25
        CM_PER_ENCODER = (self.wheelDiameter * _PI) / self.encoderPerRotation
        MAX_RUN_TIME = 10000
        FILTER_ALPHA = 0.2
        I_OUTPUT_RATIO = 0.3
        D_OUTPUT_RATIO = 0.5

        targetEncoder = int(abs(distance / CM_PER_ENCODER))
        if targetEncoder <= 0:
            _run12(0, 0)
            return

        maxSpeedActual = int(_constrain(maxSpeed, minSpeed, MAX_SPEED_LIMIT))
        currentSpeed = minSpeed

        accEncoder = targetEncoder * ACCEL_RATIO
        decEncoder = targetEncoder * DECEL_RATIO
        uniformEncoder = targetEncoder - accEncoder - decEncoder
        if uniformEncoder < 0:
            ratio = 1.0 / (ACCEL_RATIO + DECEL_RATIO)
            accEncoder *= ratio
            decEncoder *= ratio
            uniformEncoder = 0

        startEnc1 = self.getenc_count(1)
        startEnc2 = self.getenc_count(2)
        encoderTraveled = 0
        lastControlTime = 0
        funcStartTick = time.ticks_ms()
        lastDtTick = time.ticks_ms()
        filterYawAngle = 0.0

        dirSign = 1.0 if forward else -1.0

        self.updateGyro()
        rawInitYaw = self.getGyroAngleZ()
        targetAngleZ = rawInitYaw
        filterYawAngle = rawInitYaw

        angleErrorLast = 0.0
        angle_I = 0.0
        I_OUTPUT_LIMIT = maxSpeedActual * I_OUTPUT_RATIO
        D_OUTPUT_LIMIT = maxSpeedActual * D_OUTPUT_RATIO

        try:
            while encoderTraveled < targetEncoder:
                currentTime = time.ticks_ms()

                if time.ticks_diff(currentTime, funcStartTick) > MAX_RUN_TIME:
                    break

                if time.ticks_diff(currentTime, lastControlTime) < CONTROL_INTERVAL:
                    time.sleep_ms(0)
                    continue

                dt = time.ticks_diff(currentTime, lastDtTick) / 1000.0
                dt = _constrain(dt, 0.004, 0.05)
                lastDtTick = currentTime
                lastControlTime = currentTime

                rawYaw = self.getGyroAngleZ()
                filterYawAngle = FILTER_ALPHA * rawYaw + (1 - FILTER_ALPHA) * filterYawAngle
                currentAngleZ = filterYawAngle

                currEnc1 = self.getenc_count(1)
                currEnc2 = self.getenc_count(2)
                travel1 = dirSign * (currEnc1 - startEnc1)
                travel2 = dirSign * (currEnc2 - startEnc2)
                encoderTraveled = int((travel1 + travel2) / 2)
                remaining = targetEncoder - encoderTraveled

                if encoderTraveled < accEncoder:
                    ratio = smoothStep(float(encoderTraveled) / accEncoder)
                    currentSpeed = minSpeed + (maxSpeedActual - minSpeed) * ratio
                elif encoderTraveled < accEncoder + uniformEncoder:
                    currentSpeed = maxSpeedActual
                else:
                    ratio = smoothStep(float(remaining) / decEncoder)
                    currentSpeed = minSpeed + (maxSpeedActual - minSpeed) * ratio
                currentSpeed = int(_constrain(currentSpeed, minSpeed, MAX_SPEED_LIMIT))

                angleError = currentAngleZ - targetAngleZ
                angle_P = Kp * angleError

                if Ki > 1e-6:
                    angle_I += angleError * dt
                    iOutput = Ki * angle_I
                    iOutput = _constrain(iOutput, -I_OUTPUT_LIMIT, I_OUTPUT_LIMIT)
                    angle_I = iOutput / Ki
                else:
                    angle_I = 0.0
                angle_II = Ki * angle_I

                angle_D = (angleError - angleErrorLast) / dt
                angleErrorLast = angleError
                angle_DD = Kd * angle_D
                angle_DD = _constrain(angle_DD, -D_OUTPUT_LIMIT, D_OUTPUT_LIMIT)

                angle_DIR = angle_P + angle_II + angle_DD

                baseSpd = dirSign * currentSpeed
                leftSpeed = int(_constrain(baseSpd - angle_DIR, -MAX_SPEED_LIMIT, MAX_SPEED_LIMIT))
                rightSpeed = int(_constrain(baseSpd + angle_DIR, -MAX_SPEED_LIMIT, MAX_SPEED_LIMIT))
                _run12(leftSpeed, rightSpeed)
        finally:
            _run12(0, 0)
            time.sleep_ms(50)

    # ==================== 陀螺仪锁航向 + 数路口 ====================
    def gyroPidStraightUntilLine(self, forward, junctionCountTarget, minSpeed, maxSpeed,
                                 Kp, Ki, Kd, lineSensorIndex, detectionMode, seeyuzhi, distance):
        MAX_SPEED_LIMIT = 100
        ACCEL_ENCODER = 200
        CONTROL_INTERVAL = 5
        JUNCTION_MIN_INTERVAL = 150
        MAX_RUN_TIME = 30000
        FILTER_ALPHA = 0.2
        I_OUTPUT_RATIO = 0.3
        D_OUTPUT_RATIO = 0.5

        self.updateGyro()
        rawInitYaw = self.getGyroAngleZ()
        targetAngleZ = rawInitYaw
        filterYawAngle = targetAngleZ

        maxSpeedActual = int(_constrain(maxSpeed, minSpeed, MAX_SPEED_LIMIT))
        currentSpeed = minSpeed
        dirSign = 1.0 if forward else -1.0

        startEnc1 = self.getenc_count(1)
        startEnc2 = self.getenc_count(2)
        encoderTraveled = 0

        angleErrorLast = 0.0
        angle_I = 0.0

        junctionCounter = 0
        inJunction = False
        lastJunctionTime = 0
        lastControlTime = 0

        funcStartTick = time.ticks_ms()
        lastDtTick = time.ticks_ms()

        I_OUTPUT_LIMIT = maxSpeedActual * I_OUTPUT_RATIO
        D_OUTPUT_LIMIT = maxSpeedActual * D_OUTPUT_RATIO

        try:
            while junctionCounter < junctionCountTarget:
                currentTime = time.ticks_ms()

                if time.ticks_diff(currentTime, funcStartTick) > MAX_RUN_TIME:
                    break

                currEnc1 = self.getenc_count(1)
                currEnc2 = self.getenc_count(2)
                travel1 = dirSign * (currEnc1 - startEnc1)
                travel2 = dirSign * (currEnc2 - startEnc2)
                encoderTraveled = int((travel1 + travel2) / 2)

                if time.ticks_diff(currentTime, lastControlTime) >= CONTROL_INTERVAL:
                    lastControlTime = currentTime

                    dt = time.ticks_diff(currentTime, lastDtTick) / 1000.0
                    dt = _constrain(dt, 0.004, 0.05)
                    lastDtTick = currentTime

                    if encoderTraveled < ACCEL_ENCODER:
                        ratio = smoothStep(float(encoderTraveled) / ACCEL_ENCODER)
                        currentSpeed = minSpeed + (maxSpeedActual - minSpeed) * ratio
                    else:
                        currentSpeed = maxSpeedActual
                    currentSpeed = int(_constrain(currentSpeed, minSpeed, MAX_SPEED_LIMIT))

                    rawYaw = self.getGyroAngleZ()
                    filterYawAngle = FILTER_ALPHA * rawYaw + (1 - FILTER_ALPHA) * filterYawAngle
                    currentAngleZ = filterYawAngle
                    angleError = currentAngleZ - targetAngleZ

                    angle_P = Kp * angleError

                    if Ki > 1e-6:
                        angle_I += angleError * dt
                        iOutput = Ki * angle_I
                        iOutput = _constrain(iOutput, -I_OUTPUT_LIMIT, I_OUTPUT_LIMIT)
                        angle_I = iOutput / Ki
                    else:
                        angle_I = 0.0
                    angle_II = Ki * angle_I

                    angle_D = (angleError - angleErrorLast) / dt
                    angleErrorLast = angleError
                    angle_DD = Kd * angle_D
                    angle_DD = _constrain(angle_DD, -D_OUTPUT_LIMIT, D_OUTPUT_LIMIT)

                    angle_DIR = angle_P + angle_II + angle_DD

                    baseSpd = dirSign * currentSpeed
                    leftSpeed = int(_constrain(baseSpd - angle_DIR, -MAX_SPEED_LIMIT, MAX_SPEED_LIMIT))
                    rightSpeed = int(_constrain(baseSpd + angle_DIR, -MAX_SPEED_LIMIT, MAX_SPEED_LIMIT))
                    _run12(leftSpeed, rightSpeed)

                lineSensorValue = motorrun.GetLightVal(lineSensorIndex)
                lineDetected = (lineSensorValue < seeyuzhi) if detectionMode == 0 else (lineSensorValue > seeyuzhi)

                if lineDetected:
                    if (not inJunction
                            and time.ticks_diff(time.ticks_ms(), lastJunctionTime) > JUNCTION_MIN_INTERVAL):
                        inJunction = True
                        junctionCounter += 1
                        lastJunctionTime = time.ticks_ms()
                        if junctionCounter >= junctionCountTarget:
                            break
                else:
                    inJunction = False

                time.sleep_ms(1)

            if distance > 0 and junctionCounter >= junctionCountTarget:
                self.driveStraight(forward, minSpeed, minSpeed, 0.5, 0.01, 0.1, distance)
        finally:
            _run12(0, 0)

    # ==================== 陀螺仪单步直行（由主循环反复调用） ====================
    def IMU_StraightControl(self, forward, targetSpeed, Kp, Ki, Kd):
        MAX_SPEED_LIMIT = 100
        CONTROL_INTERVAL = 5
        FILTER_ALPHA = 0.3
        P_OUTPUT_RATIO = 0.8
        I_OUTPUT_RATIO = 0.3
        D_OUTPUT_RATIO = 0.5
        I_DEADBAND = 0.2

        currentTime = time.ticks_ms()

        # targetSpeed = -1 是"重置基准"的约定
        if targetSpeed == -1:
            self._imu_needReset = True
            _run12(0, 0)
            return

        if self._imu_needReset:
            rawInitYaw = self.getGyroAngleZ()
            self._imu_targetYaw = rawInitYaw
            self._imu_filterYaw = rawInitYaw
            self._imu_lastCtrl = currentTime
            self._imu_lastDt = currentTime
            self._imu_errLast = 0.0
            self._imu_I = 0.0
            self._imu_needReset = False
            return

        if time.ticks_diff(currentTime, self._imu_lastCtrl) < CONTROL_INTERVAL:
            return

        dt = time.ticks_diff(currentTime, self._imu_lastDt) / 1000.0
        dt = _constrain(dt, 0.004, 0.05)
        self._imu_lastDt = currentTime
        self._imu_lastCtrl = currentTime

        rawYaw = self.getGyroAngleZ()
        self._imu_filterYaw = FILTER_ALPHA * rawYaw + (1 - FILTER_ALPHA) * self._imu_filterYaw
        currentAngleZ = self._imu_filterYaw

        dirSign = 1.0 if forward else -1.0
        targetSpeed = int(_constrain(targetSpeed, 0, MAX_SPEED_LIMIT))

        P_OUTPUT_LIMIT = MAX_SPEED_LIMIT * P_OUTPUT_RATIO
        I_OUTPUT_LIMIT = MAX_SPEED_LIMIT * I_OUTPUT_RATIO
        D_OUTPUT_LIMIT = MAX_SPEED_LIMIT * D_OUTPUT_RATIO

        angleError = currentAngleZ - self._imu_targetYaw

        angle_P = Kp * angleError
        angle_P = _constrain(angle_P, -P_OUTPUT_LIMIT, P_OUTPUT_LIMIT)

        if Ki > 1e-6:
            if abs(angleError) > I_DEADBAND:
                self._imu_I += angleError * dt
            iOutput = Ki * self._imu_I
            iOutput = _constrain(iOutput, -I_OUTPUT_LIMIT, I_OUTPUT_LIMIT)
            self._imu_I = iOutput / Ki
        else:
            self._imu_I = 0.0
        angle_II = Ki * self._imu_I

        angle_D = (angleError - self._imu_errLast) / dt
        self._imu_errLast = angleError
        angle_DD = Kd * angle_D
        angle_DD = _constrain(angle_DD, -D_OUTPUT_LIMIT, D_OUTPUT_LIMIT)

        angle_DIR = angle_P + angle_II + angle_DD

        baseSpd = dirSign * targetSpeed
        baseAbs = abs(baseSpd)
        maxDelta = baseAbs * 0.6
        if maxDelta < 0.0:
            maxDelta = 0.0
        delta = _constrain(angle_DIR, -maxDelta, maxDelta)

        leftSpeed = int(_constrain(int(round(baseSpd - delta)), -MAX_SPEED_LIMIT, MAX_SPEED_LIMIT))
        rightSpeed = int(_constrain(int(round(baseSpd + delta)), -MAX_SPEED_LIMIT, MAX_SPEED_LIMIT))
        _run12(leftSpeed, rightSpeed)

    def resetIMUStraight(self):
        self.IMU_StraightControl(True, -1, 0, 0, 0)

    # ==================== 超声波障碍计数 ====================
    def ultraObstacleCnt(self, trigPin, echoPin, triggerDist, obstacleInterval=0):
        ULTRA_LEAVE_FILTER = 50
        ULTRA_TIMEOUT_DIST = 180.0

        if trigPin != 0 and echoPin != 0:
            # 配置模式
            self._us_trig = trigPin
            self._us_echo = echoPin
            if triggerDist > 0:
                self._us_distTh = float(triggerDist)
            self._us_interval = obstacleInterval
            self._us_active = False
            self._us_count = 0
            self._us_lastCount = 0
            self._us_lastSeen = 0
            self._us_trigPin = machine.Pin(trigPin, machine.Pin.OUT, value=0)
            self._us_echoPin = machine.Pin(echoPin, machine.Pin.IN)
            return 0

        if self._us_trig == 0 or self._us_echo == 0:
            return 0

        # HC-SR04 触发
        self._us_trigPin.value(0)
        time.sleep_us(2)
        self._us_trigPin.value(1)
        time.sleep_us(10)
        self._us_trigPin.value(0)
        pulseTime = machine.time_pulse_us(self._us_echoPin, 1, 11020)

        dist = ULTRA_TIMEOUT_DIST
        if pulseTime > 0:
            dist = pulseTime / 58.0

        now = time.ticks_ms()
        currentDetect = (dist < self._us_distTh)

        if currentDetect:
            if not self._us_active:
                intervalOk = (self._us_interval == 0
                              or self._us_lastCount == 0
                              or time.ticks_diff(now, self._us_lastCount) >= self._us_interval)
                if intervalOk:
                    self._us_count += 1
                    self._us_lastCount = now
                self._us_active = True
            self._us_lastSeen = now
        else:
            if self._us_active:
                if time.ticks_diff(now, self._us_lastSeen) > ULTRA_LEAVE_FILTER:
                    self._us_active = False
                    self._us_lastSeen = 0
            else:
                self._us_lastSeen = 0
        return self._us_count

    # ==================== 两驱绕外侧轮公转 ====================
    def twoWheelRotateAroundSide(self, angleDeg, radius, speed, kp, ki, kd, side, radiusK):
        absAngle = abs(angleDeg)
        if absAngle < 1.0:
            return

        D = self.wheelbase / 2.0 + abs(radius)
        r_in = abs(radius)
        r_out = D + self.wheelbase / 2.0

        speed_ratio = (r_in / r_out) if r_out > 0.01 else 0.0
        speed_ratio = _constrain(speed_ratio, 0.0, 0.95)
        speed_ratio *= radiusK
        speed_ratio = _constrain(speed_ratio, 0.0, 0.95)

        dirSign = 1.0 if speed >= 0 else -1.0
        targetAngle = absAngle * (dirSign * side)

        self.updateGyro()
        startYaw = self.getGyroAngleZ()
        accumulatedAngle = 0.0
        lastYaw = startYaw

        rotIntegral = 0.0
        lastErr = 0.0
        lastTime = time.ticks_ms()

        spd = _constrain(abs(speed), 0.0, 100.0)
        if spd < 1.0:
            spd = 1.0

        startTime = time.ticks_ms()
        maxRunTime = 3000 + int(absAngle * 30)
        allowErr = 2.0

        try:
            while True:
                if time.ticks_diff(time.ticks_ms(), startTime) > maxRunTime:
                    break

                nowYaw = self.getGyroAngleZ()
                accumulatedAngle += (nowYaw - lastYaw)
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

                outerSpeed = rotFactor * spd
                innerSpeed = outerSpeed * speed_ratio

                if abs(outerSpeed) < 1.0:
                    outerSpeed = 0.0
                    innerSpeed = 0.0

                if absErr < 10.0:
                    outerSpeed *= 0.85
                    innerSpeed *= 0.85

                if side > 0:
                    leftSpeed = int(outerSpeed)
                    rightSpeed = int(innerSpeed)
                else:
                    rightSpeed = -int(outerSpeed)
                    leftSpeed = -int(innerSpeed)

                leftSpeed = int(_constrain(leftSpeed, -100, 100))
                rightSpeed = int(_constrain(rightSpeed, -100, 100))

                _run12(leftSpeed, rightSpeed)
                time.sleep_ms(2)

                if absErr <= allowErr:
                    rotIntegral = 0.0
                    _run12(0, 0)
                    time.sleep_ms(30)

                    confirmYaw = self.getGyroAngleZ()
                    accumulatedAngle += (confirmYaw - lastYaw)
                    lastYaw = confirmYaw

                    if abs(targetAngle - accumulatedAngle) <= allowErr * 1.5:
                        break
        finally:
            _run12(0, 0)
