# letu_ui.py —— “屏幕显示文字 / 任务” Python 积木的运行时
# 说明：
#   1) 优先复用板子菜单里已经建好的 OLED 对象（menu.oled），不重复初始化 I2C；
#   2) 文字按“第 N 行”保存，任意一行改动都会整屏重绘（其它行不会丢）；
#   3) 字体走固件里 sh1106.ctext（12px 中文），1 行 12 像素，最多显示 5 行。

import time

_scr = None
_lines = {}          # {行号: (文字, 是否居中)}
_W = 128

TASK_MAX = 12        # 与菜单里的任务槽数量一致


def screen():
    """返回 OLED 对象；拿不到返回 None（不抛异常）。"""
    global _scr
    if _scr is not None:
        return _scr
    try:
        import menu
        o = getattr(menu, "oled", None)
        if o is not None:
            _scr = o
            return _scr
    except Exception:
        pass
    try:
        import machine
        import sh1106
        i2c = None
        for _ in range(3):
            try:
                i2c = machine.I2C(0, scl=machine.Pin(9), sda=machine.Pin(8), freq=400000)
                break
            except Exception:
                time.sleep_ms(50)
        if i2c is None:
            return None
        _scr = sh1106.SH1106(i2c, addr=0x3C, w=128, h=64, font=False)
        return _scr
    except Exception:
        return None


def _redraw():
    scr = screen()
    if scr is None:
        return
    try:
        scr.fill(0)
        for ln in sorted(_lines):
            s, center = _lines[ln]
            y = (int(ln) - 1) * 12
            if y < 0 or y > 52:
                continue
            if center:
                try:
                    w = scr.cwidth(s, 12)
                except Exception:
                    w = 6 * len(s)
                x = (_W - w) // 2
                if x < 0:
                    x = 0
            else:
                x = 0
            scr.ctext(s, x, y, 1, 12)
        scr.show()
    except Exception:
        pass


def text(s, line=1):
    """在第 line 行显示文字 s（字符串）。"""
    try:
        _lines[int(line)] = (str(s), False)
    except Exception:
        return
    _redraw()


def text_center(s, line=1):
    """在第 line 行居中显示文字 s。"""
    try:
        _lines[int(line)] = (str(s), True)
    except Exception:
        return
    _redraw()


def clear():
    """清屏（同时清掉记录下来的各行文字）。"""
    _lines.clear()
    scr = screen()
    if scr is None:
        return
    try:
        scr.fill(0)
        scr.show()
    except Exception:
        pass


def flush():
    """把当前记录的文字整屏重绘一遍。"""
    _redraw()


def task_id(default=1):
    """当前任务号：任务脚本里由菜单注入全局 TASK_ID，没有就用 default。"""
    try:
        return int(TASK_ID)      # noqa: F821  （菜单 run_task 注入的全局）
    except Exception:
        return default
