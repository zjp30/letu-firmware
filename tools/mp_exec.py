# -*- coding: utf-8 -*-
"""在板子 REPL 上执行一段 MicroPython 代码并打印结果（不碰 DTR/RTS 的下载脚）。

为什么不用 mpremote/ampy：它们一开串口就拉 DTR，板子会掉进下载模式。

用法：
  python tools/mp_exec.py -p COM18 -c "print(123)"
  python tools/mp_exec.py -p COM18 -f test.py
  python tools/mp_exec.py -p COM18 -c "..." --reset      # 先复位再执行
"""
import argparse
import sys
import time

import serial


def run(port, code, reset=False, baud=115200):
    s = serial.Serial(port, baud, timeout=0.3)
    try:
        s.dtr = False
        s.rts = False
        time.sleep(0.2)
        if reset:
            s.rts = True
            time.sleep(0.15)
            s.rts = False
            time.sleep(2.0)
        # 打断正在跑的程序，回到 REPL
        for _ in range(2):
            s.write(b'\r\x03\x03')
            time.sleep(0.6)
        s.reset_input_buffer()
        # 粘贴模式：避免缩进/换行被 REPL 吃掉
        s.write(b'\x05')
        time.sleep(0.3)
        s.write(code.replace('\r\n', '\n').encode('utf-8'))
        time.sleep(0.3)
        s.write(b'\x04')
        out = bytearray()
        t0 = time.time()
        while time.time() - t0 < 12:
            chunk = s.read(4096)
            if chunk:
                out.extend(chunk)
                t0 = time.time()
            else:
                if out:
                    break
        text = out.decode('utf-8', 'replace')
        return text
    finally:
        try:
            s.dtr = False
            s.rts = False
        except Exception:
            pass
        s.close()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('-p', '--port', default='COM18')
    ap.add_argument('-c', '--code')
    ap.add_argument('-f', '--file')
    ap.add_argument('--reset', action='store_true')
    a = ap.parse_args()
    if a.file:
        code = open(a.file, encoding='utf-8').read()
    elif a.code:
        code = a.code
    else:
        raise SystemExit(__doc__)
    print(run(a.port, code, a.reset))


if __name__ == '__main__':
    main()
