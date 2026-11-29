# smd.py —— 正点原子 SMD 闭环步进驱动器（对应 Arduino 的 smd.h + process_frame.h）
#
# 帧格式（和原库逐字节一致）：
#     C5 | 地址 | 功能码 | 数据… | 校验和 | 5C
#   校验和 = 前面所有字节求和取低 8 位（含帧头、地址、功能码、数据）
#
# 原库细节，注意别改：
#   · 绝对/相对位置模式的数据是 dir, acc, speed(2B 高字节在前), pulses(4B 高字节在前)，
#     后面还带一个 0x00 填充字节再算校验和（原库 cmd[11] 留 0 就是这个用途）。
#   · 速度模式的速度是 float32，字节顺序 big-endian。
#   · 校准编码器/恢复出厂 这类指令驱动器要 3 秒才回，块里给的是 handle_ack(3000)。
#   · smd_angle_to_zero 驱动器不回 ack，块里只 delay(20)。
#
# 用法（和 Mixly 块的函数名一一对应）：
#   import smd
#   smd.init(tx=47, rx=37, baud=115200)
#   smd.smd_motor_enable(1, 1)
#   smd.handle_ack(50)
#   smd.smd_pos_rel_mode(1, 0, 100, 300, 51200)
#   smd.handle_ack(50)

import machine
import time
import struct

FRAME_HEAD = 0xC5
FRAME_TAIL = 0x5C

# 功能码（与 smd.h 的 FUN_CODE_TYPE 一致）
FCT_CAL_ENCODER = 0x01
FCT_RESTART = 0x02
FCT_RESET_FACTORY = 0x03
FCT_PARAM_SAVE = 0x04
FCT_READ_TOTAL_PULSE = 0x28
FCT_READ_ROTATE_SPEED = 0x29
FCT_READ_POS = 0x2A
FCT_READ_POS_ERROR = 0x2B
FCT_READ_MOTOR_STA = 0x2C
FCT_READ_ENABLE_STA = 0x2F
FCT_READ_ARRIVED_STA = 0x30
FCT_SET_SLAVE_ADD = 0x60
FCT_SET_GROUP_ADD = 0x61
FCT_SET_MODE = 0x62
FCT_SET_STEP = 0x65
FCT_ORIGIN_SET_LEFT_POS = 0x90
FCT_ORIGIN_READ_STA = 0x96
FCT_ORIGIN_AOTO_ZERO = 0x97
FCT_ORIGIN_SET_RIGHT_POS = 0x98
FCT_ORIGIN_SWITCH = 0x99
FCT_SPEED_MODE = 0xF1
FCT_POS_MODE = 0xF2
FCT_POS_REL_MODE = 0xF3
FCT_ANGLE_ZERO = 0xF8
FCT_MOTOR_ENABLE = 0xFA
FCT_CLEAR_STATE = 0xFB
FCT_STOP_NOW = 0xFC

_ACK_OK = 0x01
_ACK_MSG = {
    0xE1: "帧长度不足",
    0xE2: "帧头有误",
    0xE3: "帧尾有误",
    0xE4: "校验和错误",
    0xE5: "不支持的功能码",
    0xE6: "数据不合法",
}

_uart = None
_last_ack = None
_last_tx = b""


# ---------------- 底层 ----------------
def init(tx=47, rx=37, baud=115200, uart_id=1):
    """初始化和驱动器通信的串口（原库 Serial1.begin(baud, SERIAL_8N1, rx, tx)）"""
    global _uart
    try:
        _uart = machine.UART(uart_id, baudrate=baud, bits=8, parity=None, stop=1,
                             tx=machine.Pin(tx), rx=machine.Pin(rx))
        time.sleep_ms(100)          # 原库 delay(100) 等驱动器上电就绪
        return True
    except Exception:
        _uart = None
        return False


def deinit():
    global _uart
    if _uart:
        try:
            _uart.deinit()
        except Exception:
            pass
    _uart = None


def checksum(data):
    s = 0
    for b in data:
        s = (s + b) & 0xFF
    return s


def _build(addr, func, data=b""):
    buf = bytearray()
    buf.append(FRAME_HEAD)
    buf.append(addr & 0xFF)
    buf.append(func & 0xFF)
    buf += data
    buf.append(checksum(buf))
    buf.append(FRAME_TAIL)
    return bytes(buf)


def _send(addr, func, data=b"", pad=False):
    global _last_tx
    if _uart is None:
        return False
    if pad:                          # 位置模式：校验和之前多一个 0x00
        data = bytes(data) + b"\x00"
    frame = _build(addr, func, data)
    try:
        _uart.write(frame)
        _last_tx = frame
        return True
    except Exception:
        return False


def _u16(v):
    v &= 0xFFFF
    return bytes(((v >> 8) & 0xFF, v & 0xFF))


def _u32(v):
    v &= 0xFFFFFFFF
    return bytes(((v >> 24) & 0xFF, (v >> 16) & 0xFF, (v >> 8) & 0xFF, v & 0xFF))


# ---------------- 系统指令 ----------------
def smd_cal_encoder(addr):
    return _send(addr, FCT_CAL_ENCODER)


def smd_restart(addr):
    return _send(addr, FCT_RESTART)


def smd_reset_factory(addr):
    return _send(addr, FCT_RESET_FACTORY)


def smd_param_save(addr):
    return _send(addr, FCT_PARAM_SAVE)


# ---------------- 参数设置 ----------------
def smd_set_slave_add(addr, new_addr):
    return _send(addr, FCT_SET_SLAVE_ADD, bytes((new_addr & 0xFF,)))


def smd_set_group_add(addr, new_addr):
    return _send(addr, FCT_SET_GROUP_ADD, bytes((new_addr & 0xFF,)))


def smd_set_mode(addr, mode):
    return _send(addr, FCT_SET_MODE, bytes((mode & 0xFF,)))


def smd_set_step(addr, step):
    return _send(addr, FCT_SET_STEP, _u16(step))


# ---------------- 限位 / 回零 ----------------
def smd_origin_set_left_pos(addr, pos):
    return _send(addr, FCT_ORIGIN_SET_LEFT_POS, _u32(pos))


def smd_origin_set_right_pos(addr, pos):
    return _send(addr, FCT_ORIGIN_SET_RIGHT_POS, _u32(pos))


def smd_origin_l_r_switch(addr, ctrl):
    return _send(addr, FCT_ORIGIN_SWITCH, bytes((ctrl & 0xFF,)))


def smd_origin_aoto_zero(addr, flag):
    return _send(addr, FCT_ORIGIN_AOTO_ZERO, bytes((flag & 0xFF,)))


def smd_origin_read_sta(addr):
    return _send(addr, FCT_ORIGIN_READ_STA)


# ---------------- 运动 ----------------
def smd_speed_mode(addr, dir, acc, speed):
    """闭环速度模式；speed 是 float32（原库按 float 传入，块里是 (float)(x)）"""
    data = bytes((dir & 0xFF, acc & 0xFF)) + struct.pack(">f", float(speed))
    return _send(addr, FCT_SPEED_MODE, data)


def smd_pos_mode(addr, dir, acc, speed, pulses):
    """闭环绝对位置模式；pulses 是目标位置脉冲数"""
    data = bytes((dir & 0xFF, acc & 0xFF)) + _u16(speed) + _u32(pulses)
    return _send(addr, FCT_POS_MODE, data, pad=True)


def smd_pos_rel_mode(addr, dir, acc, speed, pulses):
    """闭环相对位置模式；pulses 是本次要走的脉冲数"""
    data = bytes((dir & 0xFF, acc & 0xFF)) + _u16(speed) + _u32(pulses)
    return _send(addr, FCT_POS_REL_MODE, data, pad=True)


def smd_stop_now(addr):
    """立即停止（刹车）"""
    return _send(addr, FCT_STOP_NOW)


def smd_clear_sta(addr):
    """清除状态（堵转 / 刹车 / 失能）"""
    return _send(addr, FCT_CLEAR_STATE)


def smd_angle_to_zero(addr):
    """当前位置清零；驱动器不回 ack（原块只 delay(20)）"""
    ok = _send(addr, FCT_ANGLE_ZERO)
    time.sleep_ms(20)
    return ok


def smd_motor_enable(addr, en):
    return _send(addr, FCT_MOTOR_ENABLE, bytes((en & 0xFF,)))


# ---------------- 应答 ----------------
def _strip_echo(buf):
    """MS2548 是自收发半双工，RX 会先收到自己刚发出去的那一帧（回声）。
    这里把开头的回声剥掉，只留驱动器真正的应答；剥完为空说明驱动器没应答。"""
    n = len(_last_tx)
    if n and len(buf) >= n and bytes(buf[:n]) == _last_tx:
        return bytes(buf[n:])
    return bytes(buf)


def _parse(buf):
    """返回 (addr, func, err, data) 或 None"""
    if len(buf) < 5:
        return None
    if buf[0] != FRAME_HEAD or buf[-1] != FRAME_TAIL:
        return None
    if checksum(buf[:-2]) != buf[-2]:
        return None
    return (buf[1], buf[2], buf[3], bytes(buf[4:-2]))


def handle_ack(over_time=50):
    """对应原库 handle_ack(over_time)：收应答，直到静默超过 over_time 毫秒。
    返回 0=成功收到并处理 / 1=缓冲溢出 / 2=超时没收到"""
    global _last_ack
    if _uart is None:
        print("  -> [错误] 串口未初始化，先 smd.init()")
        return 2
    buf = bytearray()
    t_last = time.ticks_ms()
    while True:
        n = _uart.any()
        if n:
            chunk = _uart.read(n)
            if chunk:
                buf += chunk
                if len(buf) >= 128:
                    return 1
                t_last = time.ticks_ms()
                continue
        if time.ticks_diff(time.ticks_ms(), t_last) > over_time:
            if not buf:
                print("  -> [超时] 没有收到任何回复！")
                return 2
            break
        time.sleep_ms(1)

    print("  -> 收到回传: " + " ".join("%02X" % b for b in buf))
    buf = _strip_echo(buf)
    if not buf:
        print("  -> [超时] 只收到自己发出去的回声，驱动器没有应答")
        return 2
    f = _parse(buf)
    if f is None:
        print("  -> 帧解析失败（帧头/帧尾/校验和不对）")
        return 2
    addr, func, err, data = f
    _last_ack = f
    if err != _ACK_OK:
        print("  -> " + _ACK_MSG.get(err, "错误码 0x%02X" % err))
        return 2
    if func == FCT_CAL_ENCODER and data:
        if data[0] == 1:
            print("校准中！")
        elif data[0] == 2:
            print("校准失败")
        elif data[0] == 3:
            print("校准成功")
    elif func == FCT_RESTART:
        print("复位成功")
    elif func == FCT_RESET_FACTORY:
        print("恢复出厂设置成功，请等待重新识别参数，电机停止则识别完成")
    elif func == FCT_PARAM_SAVE:
        print("参数保存成功")
    return 0


def last_ack():
    """最近一次解析成功的应答 (addr, func, err, data)"""
    return _last_ack
