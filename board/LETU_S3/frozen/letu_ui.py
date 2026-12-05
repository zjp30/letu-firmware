# letu_ui.py —— 板载显示的**唯一**运行时
#   行文本：text() / text_center() / clear() / flush()
#   图元：  ctext() / line() / rect() / fill_rect() / pixel() / get_pixel() / icon()
#   动画：  marquee() / type()
# 说明：
#   1) 优先复用板子菜单里已经建好的 OLED 对象（menu.oled），不重复初始化 I2C；
#   2) 文字按“第 N 行”保存，图元按调用顺序记在 _ops 里，任何改动都整屏重放，
#      所以“显示文字”和“画线/画点/图标”不会互相擦掉（以前是两套实现，会互相覆盖）；
#   3) 字体走固件里 sh1106.ctext（12px 中文），1 行 12 像素，最多 5 行。

import time

_scr = None
_lines = {}          # {行号: (文字, 是否居中)}
_ops = []            # [(kind, args)] 图元，按调用顺序重放
_W = 128

TASK_MAX = 12        # 与菜单里的任务槽数量一致

_BITMAPS = {
    'heart': b'\x00\xf8\xfc\xfe\xfe\xfc\xf8\xf0\xf0\xf8\xfc\xfe\xfe\xfc\xf8\x00\x00\x00\x01\x03\x07\x0f\x1f\x3f\x3f\x1f\x0f\x07\x03\x01\x00\x00',
    'smile': b'\x00\xf0\xf8\x3c\x1c\xde\xde\x1e\x1e\xde\xde\x1c\x3c\xf8\xf0\x00\x00\x07\x0f\x1e\x1c\x3e\x3e\x3e\x3e\x3e\x3e\x1c\x1e\x0f\x07\x00',
    'arrow': b'\xc0\xc0\xc0\xc0\xc0\xc0\xc0\xfe\xfe\xfc\xf8\xf0\xe0\xc0\xc0\x00\x03\x03\x03\x03\x03\x03\x03\x7f\x7f\x3f\x1f\x0f\x07\x03\x03\x00',
}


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


def _icon(name, x, y, scale=1):
    """画内置图标（不 show，交给 _redraw 统一刷屏）。"""
    s = screen()
    if s is None:
        return
    bits = _BITMAPS.get(str(name))
    if not bits:
        return
    sc = int(scale)
    try:
        import framebuf
        fb = framebuf.FrameBuffer(bytearray(bits), 16, 16, framebuf.MONO_VLSB)
    except Exception:
        return
    if sc <= 1:
        try:
            s.blit(fb, int(x), int(y))
        except Exception:
            pass
        return
    for yy in range(16):
        for xx in range(16):
            if fb.pixel(xx, yy):
                s.fill_rect(int(x) + xx * sc, int(y) + yy * sc, sc, sc, 1)


def _blit(kind, a):
    s = screen()
    if s is None:
        return
    try:
        if kind == "ctext":
            s.ctext(a[0], int(a[1]), int(a[2]), 1, int(a[3]))
        elif kind == "line":
            s.line(int(a[0]), int(a[1]), int(a[2]), int(a[3]), 1)
        elif kind == "rect":
            s.rect(int(a[0]), int(a[1]), int(a[2]), int(a[3]), 1)
        elif kind == "fill":
            s.fill_rect(int(a[0]), int(a[1]), int(a[2]), int(a[3]), 1)
        elif kind == "pixel":
            s.pixel(int(a[0]), int(a[1]), 1 if a[2] else 0)
        elif kind == "icon":
            _icon(a[0], a[1], a[2], a[3])
    except Exception:
        pass


def _redraw(show=True):
    """整屏重放：清屏 → 图元 → 行文本 → 刷屏。文字压在图元上面。"""
    s = screen()
    if s is None:
        return
    try:
        s.fill(0)
        for k, a in _ops:
            _blit(k, a)
        for ln in sorted(_lines):
            txt, center = _lines[ln]
            y = (int(ln) - 1) * 12
            if y < 0 or y > 52:
                continue
            if center:
                try:
                    w = s.cwidth(txt, 12)
                except Exception:
                    w = 6 * len(txt)
                x = (_W - w) // 2
                if x < 0:
                    x = 0
            else:
                x = 0
            s.ctext(txt, x, y, 1, 12)
        if show:
            s.show()
    except Exception:
        pass


def _draw_lines(s):
    for ln in sorted(_lines):
        txt, center = _lines[ln]
        y = (int(ln) - 1) * 12
        if y < 0 or y > 52:
            continue
        if center:
            try:
                w = s.cwidth(txt, 12)
            except Exception:
                w = 6 * len(txt)
            x = (_W - w) // 2
            if x < 0:
                x = 0
        else:
            x = 0
        s.ctext(txt, x, y, 1, 12)


def _redraw_line(ln):
    """只重画第 ln 行，并且只把这 12 像素对应的 2 页刷到屏上。
    数值型显示（超声波、编码器）高频刷新时用它，比整屏快很多。"""
    s = screen()
    if s is None:
        return
    try:
        y = (int(ln) - 1) * 12
        if y < 0 or y > 52:
            return
        s.fill_rect(0, y, _W, 12, 0)
        for k, a in _ops:
            _blit(k, a)
        _draw_lines(s)
        try:
            s.show_pages(y // 8, (y + 11) // 8)
        except Exception:
            s.show()
    except Exception:
        pass


# ---------------- 行文本 ----------------
def text(s, line=1):
    """在第 line 行显示文字 s（字符串）。"""
    try:
        _lines[int(line)] = (str(s), False)
    except Exception:
        return
    _redraw_line(line)


def text_center(s, line=1):
    """在第 line 行居中显示文字 s。"""
    try:
        _lines[int(line)] = (str(s), True)
    except Exception:
        return
    _redraw_line(line)


def flush():
    """把当前记录的文字和图元整屏重绘一遍。"""
    _redraw()


def clear():
    """清屏（同时清掉记录的文字和图元）。"""
    _lines.clear()
    del _ops[:]
    s = screen()
    if s is None:
        return
    try:
        s.fill(0)
        s.show()
    except Exception:
        pass


# ---------------- 图元（画上去就保留，和文字互不覆盖） ----------------
def ctext(txt, x=0, y=0, size=12):
    """在 (x,y) 画一段文字。"""
    _ops.append(("ctext", (str(txt), x, y, size)))
    _redraw()


def line(x1, y1, x2, y2):
    """画线。"""
    _ops.append(("line", (x1, y1, x2, y2)))
    _redraw()


def rect(x, y, w, h):
    """空心矩形。"""
    _ops.append(("rect", (x, y, w, h)))
    _redraw()


def fill_rect(x, y, w, h):
    """实心矩形。"""
    _ops.append(("fill", (x, y, w, h)))
    _redraw()


def pixel(x, y, on=1):
    """点一个点（on=0 擦掉）。"""
    _ops.append(("pixel", (x, y, 1 if on else 0)))
    _redraw()


def get_pixel(x, y):
    """(x,y) 处的点是不是亮的。"""
    s = screen()
    if s is None:
        return False
    try:
        return bool(s.pixel(int(x), int(y)))
    except Exception:
        return False


def icon(name, x=0, y=0, scale=1):
    """画内置图标：heart / smile / arrow。"""
    _ops.append(("icon", (name, x, y, scale)))
    _redraw()


# ---------------- 动画 ----------------
def marquee(txt, y=50, size=12, gap=50):
    """从右往左滚动一行文字。"""
    s = screen()
    if s is None:
        return
    t = str(txt)
    try:
        w = s.cwidth(t, int(size))
    except Exception:
        w = 6 * len(t)
    x = s.w
    while x > -w:
        _redraw(False)
        try:
            s.ctext(t, x, int(y), 1, int(size))
            s.show()
        except Exception:
            return
        x -= 4
        time.sleep_ms(int(gap))
    _redraw()


def type(txt, y=20, size=12, gap=200):
    """一个字一个字打出来。"""
    s = screen()
    if s is None:
        return
    t = str(txt)
    for i in range(1, len(t) + 1):
        _redraw(False)
        try:
            s.ctext(t[:i], 0, int(y), 1, int(size))
            s.show()
        except Exception:
            return
        time.sleep_ms(int(gap))


def task_id(default=1):
    """当前任务号：任务脚本里由菜单注入全局 TASK_ID，没有就用 default。"""
    try:
        return int(TASK_ID)      # noqa: F821  （菜单 run_task 注入的全局）
    except Exception:
        return default
