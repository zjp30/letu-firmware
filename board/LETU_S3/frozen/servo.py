# servo.py —— 普通舵机（对应 Arduino 版 ESP32_New_ISR_Servo）
#
# Arduino 口径：
#   ESP32_ISR_Servos.useTimer(3);                              // 选定时器，MicroPython 用 LEDC，不需要
#   idx = ESP32_ISR_Servos.setupServo(pin, minPulse, maxPulse); // 失败返回 -1
#   ESP32_ISR_Servos.setPosition(idx, 0~180);
#   ESP32_ISR_Servos.setPulseWidth(idx, us);
#
# 本模块用 machine.PWM(50Hz) + duty_u16 实现：
#   20ms 周期，占空换算 us/20000*65535，分辨率约 0.3us，够舵机用。
#
# 用法：
#   import servo
#   s = servo.Servo(4)               # 默认 500~2500us
#   s.angle(90)                      # 0~180
#   s.pulse_us(1500)                 # 直接打脉宽
#   s.release()                      # 停脉冲（舵机掉力）
#
# 270° 舵机：Arduino 块里是 (deg * 180 / 270) 再下发，这里同样处理
#   s.angle(deg, full=270)

from machine import Pin, PWM

_FREQ = 50
_PERIOD_US = 20000


def us_to_duty(us):
    """脉宽(us) -> duty_u16（50Hz，20ms 周期）"""
    if us < 0:
        us = 0
    elif us > _PERIOD_US:
        us = _PERIOD_US
    return int(us * 65535 // _PERIOD_US)


class Servo:
    def __init__(self, pin, min_us=500, max_us=2500, freq=_FREQ):
        self.pin_no = pin
        self.min_us = min_us
        self.max_us = max_us
        self.freq = freq
        self.pwm = None
        self.ok = False
        try:
            self.pwm = PWM(Pin(pin, Pin.OUT), freq=freq, duty_u16=0)
            self.ok = True
        except Exception:
            self.pwm = None          # 对应 Arduino 的 idx == -1

    # --- 角度 ---
    def angle(self, deg, full=180):
        if not self.ok:
            return
        if deg < 0:
            deg = 0
        elif deg > full:
            deg = full
        if full != 180:              # 270° 舵机：先换算成 0~180 再映射脉宽
            deg = deg * 180 // full
        us = self.min_us + (self.max_us - self.min_us) * deg // 180
        self.pwm.duty_u16(us_to_duty(us))

    # --- 直接脉宽 ---
    def pulse_us(self, us):
        if not self.ok:
            return
        self.pwm.duty_u16(us_to_duty(us))

    def center(self):
        self.angle(90)

    def release(self):
        """停脉冲：舵机不再保持力矩（Arduino 版是 detach 的等价物）"""
        if not self.ok:
            return
        try:
            self.pwm.duty_u16(0)
        except Exception:
            pass

    def deinit(self):
        if self.pwm:
            try:
                self.pwm.deinit()
            except Exception:
                pass
            self.pwm = None
            self.ok = False


# 一块板上多个舵机：按引脚缓存，重复 Servo(同一引脚) 会复用同一个 PWM 通道
_CACHE = {}


def get(pin, min_us=500, max_us=2500):
    s = _CACHE.get(pin)
    if s is None or not s.ok:
        s = Servo(pin, min_us, max_us)
        _CACHE[pin] = s
    return s


def position(pin, deg, full=180, min_us=500, max_us=2500):
    get(pin, min_us, max_us).angle(deg, full)


def pulse(pin, us, min_us=500, max_us=2500):
    get(pin, min_us, max_us).pulse_us(us)
