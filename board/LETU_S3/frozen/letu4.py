# letu4.py —— 米思齐 Python 版的“兜底”模块
#
# 作用只有一个：把那些在 ESP32-S3 上没有对应实现的积木，变成一条明确的提示，
# 而不是让整段程序抛 NameError 直接停掉。
#
# 这些积木的共同点：Arduino 版生成器里调用的是**原 C 库已经没有的函数**
# （letu-firmware 的 LetuFollower/LetuEncoder/MecanumWheel 里都搜不到），
# 也就是说它们在 Arduino 版里本来就编译不过，属于历史遗留块。
#   alignline
#   linefollower_twolight_bydistance
#   linefollower_twolight_doubleMode   （C++ 里整段被 /* */ 注释掉了）
#   rotate_by_enc
#   EncoderPID_move_Straightline
#   mecanum.readPS2Controller / yanganControl（MecanumWheel 只有 move()，没有 PS2）
#   NanoLED（GPIO13 在这块板上是 M1 编码器 A 相，不能当 LED 用）

_warned = {}


def unsupported(block, *args):
    if block not in _warned:
        _warned[block] = True
        print("[LetuRobot] 积木“%s”在 Python 版没有对应实现（原 C 库也没有同名函数），本行已跳过" % block)
    return None


def legacy_led(value):
    if "NanoLED" not in _warned:
        _warned["NanoLED"] = True
        print("[LetuRobot] NanoLED 积木在 ESP32-S3 上不可用：GPIO13 已被 M1 编码器 A 相占用")
    return None


def ps2_control(mecanum):
    if "PS2" not in _warned:
        _warned["PS2"] = True
        print("[LetuRobot] PS2 手柄积木在 Python 版没有对应实现（本板也未接 PS2 接收器），本行已跳过")
    return None
