# zlservo.py —— 众灵总线舵机（对应 Arduino 块里的 Serial2 文本协议）
#
# Arduino 口径：
#   Serial2.begin(baud, SERIAL_8N1, -1, tx_pin);      // 只要 TX，RX 给 -1 防死锁
#   servoMove(id, pwm, time_ms) -> 内部 snprintf "#%03uP%04uT%04u!" 后 Serial2.print
#   每条指令后 delay(50)，防连续指令冲突
#
# 协议是纯 ASCII，MicroPython 直接 UART 写字符串即可。
# 引脚可配置（例：tx=41, rx=42）。只接 TX 也能发，rx 随便给一个空闲脚即可。
#
# 用法：
#   import zlservo
#   z = zlservo.ZLServo(tx=41, rx=42, baud=115200)
#   z.move(3, 1500, 1000)        # #003P1500T1000!
#   z.unload(3)                  # 释放扭力
#   z.close()

from machine import UART, Pin
import time


class ZLServo:
    def __init__(self, tx=41, rx=42, baud=115200, uart_id=2, gap_ms=50):
        self.gap_ms = gap_ms
        self.uart = None
        self.ok = False
        try:
            self.uart = UART(uart_id, baudrate=baud, bits=8, parity=None, stop=1,
                             tx=Pin(tx), rx=Pin(rx) if rx is not None else None)
            self.ok = True
        except Exception:
            self.uart = None

    # ---------- 底层 ----------
    def _send(self, s, gap=None):
        if not self.ok:
            return False
        try:
            self.uart.write(s)
        except Exception:
            return False
        time.sleep_ms(self.gap_ms if gap is None else gap)
        return True

    # ---------- 运动 ----------
    def move(self, sid, pwm, time_ms=1000):
        """#003P1500T1000!（pwm 500~2500，时间 ms）"""
        return self._send("#%03dP%04dT%04d!" % (sid, pwm, time_ms))

    # ---------- 配置 ----------
    def set_mode(self, sid, mode):
        """mode 是协议里的字符串，如 '0'/'1'"""
        return self._send("#%03dPMOD%s!" % (sid, mode))

    def set_id(self, old_id, new_id):
        return self._send("#%03dPID%03d!" % (old_id, new_id), 100)

    def unload(self, sid):
        """释放扭力 PULK"""
        return self._send("#%03dPULK!" % sid)

    def load(self, sid):
        """恢复扭力 PULR"""
        return self._send("#%03dPULR!" % sid)

    def stop(self, sid):
        """PDST"""
        return self._send("#%03dPDST!" % sid)

    def set_init_pos(self, sid):
        """把当前位置设为开机初始位置 PCSD"""
        return self._send("#%03dPCSD!" % sid)

    def cmd(self, sid, code):
        """任意无参数指令：cmd(3, 'PDST')"""
        return self._send("#%03d%s!" % (sid, code))

    def set_limit(self, sid, code):
        """限位设置，对应块的 PLIM 系列：set_limit(3, 'PDMN') / 'PDMX'"""
        return self.cmd(sid, code)

    def close(self):
        if self.uart:
            try:
                self.uart.deinit()
            except Exception:
                pass
            self.uart = None
            self.ok = False
