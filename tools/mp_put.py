# -*- coding: utf-8 -*-
"""不依赖 mpremote 的写文件小工具（绕开 mpremote 拉 DTR 把板子带进下载模式的问题）。

这块板子的 DTR 接在 GPIO0 上：mpremote / ampy 一接管串口就会把 BOOT 拉低，
片子重启就进 DOWNLOAD 模式，raw REPL 自然进不去。这里全程 DTR=False，只发 Ctrl-C。

用法：
  python tools/mp_put.py COM18 <本地文件> /main.py
  python tools/mp_put.py COM18 --cmd "import os;print(os.listdir('/'))"
"""
import base64
import sys
import time

import serial


def open_port(port):
    ser = serial.Serial(port, 115200, timeout=0.2)
    ser.dtr = False
    ser.rts = False
    return ser


def hard_reset(ser):
    """DTR 保持低（GPIO0 不拉低），用 RTS 打一下 EN，正常启动。"""
    ser.dtr = False
    ser.rts = False
    time.sleep(0.2)
    ser.rts = True
    time.sleep(0.12)
    ser.rts = False
    time.sleep(1.5)


def read_until(ser, token, timeout=6.0):
    buf = b''
    end = time.time() + timeout
    while time.time() < end:
        chunk = ser.read(256)
        if chunk:
            buf += chunk
            if token in buf:
                return buf
    return buf


def enter_raw(ser):
    # boot.py 会拉菜单，main.py 兜底还会再拉一次，所以要连按几下 Ctrl-C 才能落到 >>>。
    for _ in range(6):
        ser.write(b'\r\x03')
        time.sleep(0.35)
        if b'>>>' in ser.read(4096):
            break
    ser.write(b'\r\x03')
    time.sleep(0.3)
    ser.write(b'\x01')                 # Ctrl-A
    r = read_until(ser, b'raw REPL', 4)
    return b'raw REPL' in r


def exec_code(ser, code):
    ser.write(code.encode() + b'\x04')
    out = read_until(ser, b'\x04', 20)
    return out


def main():
    port = sys.argv[1]
    ser = open_port(port)
    try:
        if not enter_raw(ser):
            print('尝试复位后再进一次…')
            hard_reset(ser)
            if not enter_raw(ser):
                print('进入 raw REPL 失败:', read_until(ser, b'x', 1)[:200])
                return 1
        if sys.argv[2] == '--cmd':
            print(exec_code(ser, sys.argv[3]).decode('utf-8', 'replace'))
        else:
            local, remote = sys.argv[2], sys.argv[3]
            data = open(local, 'rb').read()
            b64 = base64.b64encode(data).decode()
            code = ("import binascii\n"
                    "d=binascii.a2b_base64('%s')\n"
                    "f=open('%s','wb')\n"
                    "f.write(d)\n"
                    "f.close()\n"
                    "print('WROTE',len(d))" % (b64, remote))
            out = exec_code(ser, code)
            print(out.decode('utf-8', 'replace'))
        ser.write(b'\x02')             # Ctrl-B 退出 raw
        time.sleep(0.2)
        return 0
    finally:
        ser.close()


if __name__ == '__main__':
    sys.exit(main())
