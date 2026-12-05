# LETU_S3 冻结清单：把屏幕驱动 / 汉字点阵 / 菜单 / 蓝牙 REPL 直接打进固件
#
# 为什么冻结：
#   1) vfs 只有 1MB，把 75KB 脚本省下来留给任务文件（10 个任务也够用）
#   2) cn_font.py 有 53KB 源码，从 flash 读 + 编译要 1 秒多；冻结成字节码后 import 几乎瞬间完成
#   3) 刷固件会格式化 vfs，冻结进去的菜单不会丢，上电照样能进菜单
#
# 想临时改菜单怎么办：把同名 .py 传到板子根目录即可 —— 文件系统里的模块优先级高于冻结模块，
# 改完在 vfs 里跑的是你的版本，删掉又自动回到冻结版本。
#
# 注意：main.py / boot.py 不要冻结。MicroPython 启动时只会在文件系统里找这两个文件，
# 冻结的不会自动执行，刷机后需要往板子根目录传一次（几十字节）。

include("$(PORT_DIR)/boards/manifest.py")

freeze("$(BOARD_DIR)/frozen", (
    "sh1106.py",
    "cn_font.py",
    "menu.py",
    "ble_repl.py",
    "motorrun.py",
    "follower.py",
    "mecanum.py",
    "encoder.py",
    "servo.py",
    "zlservo.py",
    "tcs34725.py",
    "sr09.py",        # SR09 IIC 超声波测距（0xB4 温度补偿 / mm、cm、温度）
    "letu_sensor.py",  # 陀螺仪 + HC-SR04 读取库（积木只调一行）
    "smd.py",
    "codexpad.py",
    # —— 米思齐 Python 积木用的兼容层（Arduino 侧库在 Python 没有等价物的那几块）——
    "u8g2.py",        # u8g2 的 OLED 文本 API（firstPage/nextPage/drawUTF8/setCursor/print）
    "menutask.py",    # MenuTask 菜单任务 API
    "onebutton.py",   # OneButton 回调
    "letu4.py",       # 遗留积木的明确提示，避免 NameError 中断程序
    "letu_ui.py",     # Python 版「屏幕显示文字 / 任务」积木的运行时
))
