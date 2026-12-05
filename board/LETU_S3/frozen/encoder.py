# encoder.py —— LetuEncoder 的 Python 版（1:1 对应 LetuEncoder.cpp 的 1558 行）
#
# 硬件层全部走 letu：
#   编码器   letu.enc(1..4) / letu.enc_raw / letu.enc_reset / letu.enc_sign
#   陀螺仪   letu.yaw() / letu.gyro_z() / letu.acc() / letu.temp()
#   电机     letu.run12 或 letu.motor(1..4)
#
# 和原库的两处差异（都只在“原库在这台车上跑不通”的地方）：
#   1) 原库 motorRun12 只驱动 M1/M2（两驱口径，默认）。四轮麦轮车调 SetFourWheel(1)，
#      C 层闭环会同步四路同发；调回 SetFourWheel(0) 就回到两驱。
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
    """对应 Arduino 里的 mpu.begin()：0 成功 / -1 whoami 不对 / -2 i2c 不通
    invert=True 倒置（本车默认，yaw=+raw），与 C 层 s_gz_inv、屏幕、积木默认一致"""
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
        letu.gyro_invert(1 if flipped else 0)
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
    """0=两驱(只驱动 M1/M2)；1=四轮同驱（麦轮车用，默认）。
    同时通知 C 层：所有闭环（巡线/编码/陀螺仪）都按这个开关决定驱动几路。"""
    global _four_wheel
    _four_wheel = 1 if on else 0
    try:
        letu.four_wheel(_four_wheel)
    except Exception:
        pass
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
        """按编码器计数走：闭环在 C（letu.enc_motor_count）"""
        return letu.enc_motor_count(motorNo, KP, maxSpd, int(targetCount))

    def EncoderPID_TurnAngle(self, KP, maxSpeed, angle):
        """按周长算的转体角度：闭环在 C（letu.enc_turn_angle）"""
        return letu.enc_turn_angle(KP, maxSpeed, angle,
                                   self.wheelDiameter, self.wheelbase,
                                   self.encoderPerRotation)

    def driveStraight(self, forward, minSpeed, maxSpeed, syncKp, syncKi, syncKd, distance):
        """编码同步直行：闭环在 C（letu.drive_straight）"""
        return letu.drive_straight(1 if forward else 0, minSpeed, maxSpeed,
                                   syncKp, syncKi, syncKd, distance,
                                   self.wheelDiameter, self.encoderPerRotation)

    def EncoderPID_move_Straightline_seeline(self, forward, junctionCountTarget,
                                             speedMin, speedMax, Kp, Ki, Kd,
                                             lightID, daOrxiao, seeyuzhi, distance):
        """编码直行 + 数路口：闭环在 C（letu.enc_line_junction）"""
        return letu.enc_line_junction(1 if forward else 0, junctionCountTarget,
                                      speedMin, speedMax, Kp, Ki, Kd,
                                      lightID, 1 if daOrxiao else 0, seeyuzhi,
                                      distance, self.wheelDiameter,
                                      self.encoderPerRotation)

    def EncoderPID_StraightControl(self, forward, targetSpeed, Kp, Ki, Kd):
        """编码差速锁直行（单步）：状态在 C（letu.enc_straight_step）"""
        return letu.enc_straight_step(1 if forward else 0, targetSpeed, Kp, Ki, Kd)

    def linefollower_twolight_byEncoder(self, speedMin, speedMax, Kp, Ki, Kd, distance):
        """双光电巡线，编码器算距离：闭环在 C（letu.enc_two_line）"""
        return letu.enc_two_line(speedMin, speedMax, Kp, Ki, Kd, distance,
                                 self.wheelDiameter, self.encoderPerRotation)

    def gyroPID_TurnAngle(self, Kp, Ki, Kd, maxTurnRate, targetAngle):
        """陀螺仪原地转向：闭环在 C（letu.gyro_turn）"""
        return letu.gyro_turn(Kp, Ki, Kd, maxTurnRate, targetAngle)

    def gyroPID_TurnAngleWheel(self, Kp, Ki, Kd, maxTurnRate, targetAngle, wheelSide):
        """陀螺仪转向（定一侧轮）：闭环在 C（letu.gyro_turn_wheel）"""
        return letu.gyro_turn_wheel(Kp, Ki, Kd, maxTurnRate, targetAngle, wheelSide)

    def gyroPidStraight(self, forward, minSpeed, maxSpeed, Kp, Ki, Kd, distance):
        """陀螺仪锁航向直行：闭环在 C（letu.gyro_straight）"""
        return letu.gyro_straight(1 if forward else 0, minSpeed, maxSpeed,
                                  Kp, Ki, Kd, distance,
                                  self.wheelDiameter, self.encoderPerRotation)

    def gyroPidStraightUntilLine(self, forward, junctionCountTarget, minSpeed, maxSpeed,
                                 Kp, Ki, Kd, lineSensorIndex, detectionMode, seeyuzhi, distance):
        """陀螺仪锁航向 + 数路口：闭环在 C（letu.gyro_straight_until）"""
        return letu.gyro_straight_until(1 if forward else 0, junctionCountTarget,
                                        minSpeed, maxSpeed, Kp, Ki, Kd,
                                        lineSensorIndex, detectionMode, seeyuzhi,
                                        distance, self.wheelDiameter,
                                        self.encoderPerRotation)

    def IMU_StraightControl(self, forward, targetSpeed, Kp, Ki, Kd):
        """陀螺仪单步直行（主循环反复调用）：状态在 C（letu.imu_straight）"""
        return letu.imu_straight(1 if forward else 0, targetSpeed, Kp, Ki, Kd)

    def resetIMUStraight(self):
        return letu.imu_reset()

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
        """两驱绕外侧轮公转：闭环在 C（letu.two_wheel_orbit）"""
        return letu.two_wheel_orbit(angleDeg, radius, speed, kp, ki, kd, side,
                                    radiusK, self.wheelbase)

