# onebutton.py —— OneButton 库的 Python 版（积木用到的那几个回调）
#
# Arduino 积木里的写法：
#   OneButton button48(48, true);            -> button48 = onebutton.OneButton(48)
#   button48.attachClick(click48);           -> button48.attachClick(click48)
#   button48.tick();                         -> button48.tick()   （放主循环里一直调用）
#
# 回调函数不带参数，和 C++ 的 void f() 一致。
import machine
import time


class OneButton:
    def __init__(self, pin, active_low=True, debounce_ms=20,
                 long_press_ms=1000, double_click_ms=400):
        self.pin_no = pin
        self.active_low = active_low
        self.debounce_ms = debounce_ms
        self.long_ms = long_press_ms
        self.double_ms = double_click_ms
        try:
            mode = machine.Pin.PULL_UP if active_low else machine.Pin.PULL_DOWN
            self.pin = machine.Pin(pin, machine.Pin.IN, mode)
        except Exception:
            self.pin = None
        self._click = None
        self._double = None
        self._long_start = None
        self._long_stop = None
        self._during_long = None

        self._pressed = False
        self._last_change = 0
        self._press_ts = 0
        self._long_fired = False
        self._wait_double = False
        self._release_ts = 0

    # ---------- 注册回调 ----------
    def attachClick(self, fn):
        self._click = fn

    def attachDoubleClick(self, fn):
        self._double = fn

    def attachLongPressStart(self, fn):
        self._long_start = fn

    def attachLongPressStop(self, fn):
        self._long_stop = fn

    def attachDuringLongPress(self, fn):
        self._during_long = fn

    # ---------- 读键 ----------
    def _raw_pressed(self):
        if self.pin is None:
            return False
        v = self.pin.value()
        return (v == 0) if self.active_low else (v == 1)

    def _fire(self, fn):
        if fn:
            try:
                fn()
            except Exception as e:
                print("[OneButton] 回调出错:", e)

    def tick(self):
        now = time.ticks_ms()
        raw = self._raw_pressed()
        dt = time.ticks_diff(now, self._last_change)

        # 去抖后的边沿
        if raw != self._pressed and dt >= self.debounce_ms:
            self._last_change = now
            self._pressed = raw
            if raw:
                self._press_ts = now
                self._long_fired = False
            else:
                hold = time.ticks_diff(now, self._press_ts)
                if self._long_fired:
                    self._fire(self._long_stop)
                    self._long_fired = False
                elif hold >= self.debounce_ms:
                    if self._wait_double and time.ticks_diff(now, self._release_ts) <= self.double_ms:
                        self._wait_double = False
                        self._fire(self._double)
                    elif self._double:
                        self._wait_double = True
                        self._release_ts = now
                    else:
                        self._fire(self._click)
            return

        # 长按
        if self._pressed and not self._long_fired:
            if time.ticks_diff(now, self._press_ts) >= self.long_ms:
                self._long_fired = True
                self._wait_double = False
                self._fire(self._long_start)
        elif self._pressed and self._long_fired:
            self._fire(self._during_long)

        # 双击窗口超时 -> 结算成单击
        if self._wait_double and not self._pressed:
            if time.ticks_diff(now, self._release_ts) > self.double_ms:
                self._wait_double = False
                self._fire(self._click)
