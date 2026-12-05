# menu.py —— LetuRobot 板载菜单（仿中鸣：四宫格图标 + 下方文字）
#
# 按键：BOOT(GPIO0)=上，D48(GPIO48)=下，D46(GPIO46) 短按=确定 / 长按(>500ms)=返回
# 屏幕：SH1106 128x64，SCL=GPIO9，SDA=GPIO8
#
# 用法：
#   import menu
#   menu.run()
#
# 说明：GPIO0 是 strapping 脚，上电瞬间按住会进下载模式，所以代码里前 200ms 不采样按键。
#
import time
import machine
import os
from machine import I2C, Pin

import sh1106

# ---------------- 硬件 ----------------
I2C_SDA = 8
I2C_SCL = 9
OLED_ADDR = 0x3C
OLED_CTRL = "sh1106"   # 1.3 寸基本都是 SH1106；若 font_test 里 ssd1306 才对，就改这里
KEY_UP = 0       # BOOT
KEY_DN = 48
KEY_OK = 46      # 46 也是“按住进下载模式”的脚，只在复位瞬间判定，运行中当普通键用

_LONG_MS = 500
_DEBOUNCE_MS = 25
REPEAT_DELAY = 380     # 按住多久开始连发
REPEAT_RATE = 130      # 连发间隔
# 任务运行中长按 BOOT(GPIO0) 中断任务，判定窗口 600ms（C 侧 ABORT_HOLD_MS 同步）。
# 为什么不是 D46：D46 同时是"确定/返回"键，长按判定会和菜单的长按返回互相干扰。
# BOOT 只在"任务正在运行"期间被采样（letu.abort(True) 才使能），而那时菜单
# 主循环并不读按键，所以不会和上/下/确定的任何操作冲突。
HOLD_ABORT_MS = 600

KEYS = None            # run() 里创建的按键实例，供 run_task() 清状态

SENSOR_MS = 5          # C 层 core0 采样周期（letu.SENSOR_MS）：yaw 每 5ms 积分更新一次
YAW_POLL_MS = 40       # 屏幕刷新节拍 = 8 个采样周期；内置测试「陀螺仪」与「看Yaw」共用同一节拍
                       # 两页都用 ticks 补偿做固定周期，实际刷新间隔不随页面绘制耗时漂移


def _yaw_tick(t0):
    """陀螺仪页收尾统一走这里：把本轮补足到 YAW_POLL_MS。

    读数是 C 层 5ms 快照，页面绘制再快也不缩短节拍、再慢也不错拍，
    所以「内置测试→陀螺仪」和「修改数据→看Yaw」的数值更新速度完全一致。"""
    used = time.ticks_diff(time.ticks_ms(), t0)
    time.sleep_ms(YAW_POLL_MS - used if used < YAW_POLL_MS else 1)

# 固件级"长按中断"：letu.abort(True) 让 C 侧那个高优先级任务开始盯 BOOT 脚，
# 按住约 800ms 调 mp_sched_keyboard_interrupt()，正在跑的任务当场抛 KeyboardInterrupt。
try:
    import letu
except Exception:
    letu = None
ABORT_OK = (letu is not None) and hasattr(letu, "abort")
VER = "v2.2"          # 菜单版本（刷固件后可用串口日志确认跑的是哪一版）
# boot.py 在“刚上传完程序”时会把它设成 "prog"，run() 就直接打开“程序应用”页
BOOT_PAGE = None
BOOT_TASK = None       # boot.py 上传完程序时填任务号，run 分支直接跑它

# ---------------- 蜂鸣器（GPIO45 无源蜂鸣器，软件方波驱动） ----------------
# 为什么不用 machine.PWM：本固件 C 侧 letu 驱动用 LEDC 定时器0/通道0-7 做电机 PWM，
# 而 MicroPython 的 machine.PWM 内部通道表是空的，会把蜂鸣器强行捆到通道0 -> 电机停车时写满占空比就变成长鸣。
# 所以这里直接自己翻引脚，不碰 LEDC，也就不会影响电机。
BEEP_PIN = 45
VOL_FILE = "/volume.txt"
VOL = 1                         # 0=无声 1=小声 2=中声 3=大声（默认小声）
_DUTY = (0.0, 0.10, 0.22, 0.5)  # 高电平占一个周期的比例：占空比最大半个周期，越大越响
_bz = None


def load_vol():
    """读回上次的蜂鸣器音量（0~3）。"""
    global VOL
    try:
        f = open(VOL_FILE)
        s = f.read()
        f.close()
        VOL = max(0, min(3, int(s.strip())))
    except Exception:
        VOL = 1


def save_vol():
    try:
        f = open(VOL_FILE, "w")
        f.write(str(VOL))
        f.close()                  # 必须 close，否则下次读到的还是旧值
    except Exception:
        pass


def _bzpin():
    global _bz
    if _bz is None:
        _bz = Pin(BEEP_PIN, Pin.OUT)
        _bz.value(0)
    return _bz


def beep_off():
    """把蜂鸣器拉低静音。中断/异常/切页前都要调一下。"""
    global _bz
    if _bz is None:
        return
    try:
        _bz.value(0)
    except Exception:
        pass


def _tone(freq, ms):
    """软件方波：自己翻引脚发声，不占 LEDC 通道。VOL=0 不出声。"""
    d = _DUTY[VOL]
    if d <= 0:
        return
    p = _bzpin()
    per = 1000000 // freq                # 一个完整周期微秒数
    hi = int(per * d)
    lo = per - hi
    end = time.ticks_add(time.ticks_us(), ms * 1000)
    while time.ticks_diff(end, time.ticks_us()) > 0:
        p.value(1)
        t = time.ticks_us()
        while time.ticks_diff(time.ticks_us(), t) < hi:
            pass
        p.value(0)
        t = time.ticks_us()
        while time.ticks_diff(time.ticks_us(), t) < lo:
            pass


def beep(kind="press"):
    """press=单短声  ok=两声上扬  back=两声下沉；音量按 VOL 档"""
    if VOL <= 0:
        beep_off()
        return
    try:
        if kind == "ok":
            _tone(2100, 45)
            time.sleep_ms(25)
            _tone(2700, 45)
        elif kind == "back":
            _tone(1400, 60)
            time.sleep_ms(40)
            _tone(1000, 70)
        elif kind == "abort":              # 中断提示音：三声低沉、节奏快，与普通返回区分
            for _ in range(3):
                _tone(1000, 65)
                time.sleep_ms(35)
        elif kind == "done":               # 上传/刷机成功：三声上扬（滴-滴-滴↗）
            _tone(1800, 70)
            time.sleep_ms(45)
            _tone(2200, 70)
            time.sleep_ms(45)
            _tone(2700, 90)
        else:
            _tone(2500, 20)
    except Exception:
        pass
    finally:
        beep_off()                   # 被 KeyboardInterrupt 打断也一定拉低，否则长鸣


# ---------------- 图标（全部用图元画，尺寸自适应，不占字库） ----------------
# 每个图标都带颜色参数 c：反白格子里用 c=0 画黑线条
def icon_play(fb, x, y, s, c=1):
    # 方框 + 实心播放三角（左竖边、右尖角）
    fb.rect(x, y, s, s, c)
    cy = y + s // 2
    h = s // 2 - 2
    bx = x + s // 2 - h // 2
    for dy in range(-h, h + 1):
        w = (h - abs(dy)) * 2 // 3 + 1
        if w > 0:
            fb.hline(bx, cy + dy, w, c)


def icon_test(fb, x, y, s, c=1):
    # 方框 + 示波器波形
    fb.rect(x, y, s, s, c)
    k = s / 16.0
    amp = s / 4.0
    mid = y + s // 2
    prev = None
    for px in range(2, int(14 * k)):
        ang = (px - 2) / max(1.0, (12 * k)) * 3.2
        if ang < 1.0:
            val = -amp * (1 - abs(ang - 0.5) * 2)
        elif ang < 2.0:
            val = amp * (1 - abs(ang - 1.5) * 2)
        else:
            val = -amp * (1 - abs(ang - 2.5) * 2)
        py = int(mid + val)
        if prev:
            fb.line(prev[0], prev[1], x + px, py, c)
        prev = (x + px, py)


def icon_data(fb, x, y, s, c=1):
    # 方框 + 三根柱
    fb.rect(x, y, s, s, c)
    base = y + s - 3
    bw = max(2, s // 7)
    gap = s // 6
    for i, h in enumerate((s // 3, s // 2, s // 4)):
        bx = x + 2 + i * (bw + gap)
        fb.fill_rect(bx, base - h, bw, h, c)
    fb.hline(x + 2, base, s - 5, c)


def icon_sys(fb, x, y, s, c=1):
    # 齿轮：描边圆 + 上下左右四齿 + 中心孔
    r = s // 2 - 4
    cx, cy = x + s // 2, y + s // 2
    t = max(3, s // 6)
    try:
        fb.ellipse(cx, cy, r, r, c, 0)
        fb.ellipse(cx, cy, max(1, s // 10), max(1, s // 10), c, 0)
    except AttributeError:          # 老固件没有 ellipse
        fb.rect(cx - r, cy - r, r * 2, r * 2, c)
    fb.fill_rect(cx - t // 2, cy - r - t, t, t + 1, c)
    fb.fill_rect(cx - t // 2, cy + r - 2, t, t + 1, c)
    fb.fill_rect(cx - r - t, cy - t // 2, t + 1, t, c)
    fb.fill_rect(cx + r - 2, cy - t // 2, t + 1, t, c)


ICONS = (("程序应用", icon_play), ("内置测试", icon_test),
         ("修改数据", icon_data), ("系统设置", icon_sys))


def icon_list(fb, x, y, s, c=1):
    # 三横线 + 圆点：任务列表
    fb.rect(x, y, s, s, c)
    dot = max(2, s // 8)
    for i in range(3):
        yy = y + s // 4 + i * (s // 4)
        fb.fill_rect(x + 2, yy, dot, dot, c)
        fb.hline(x + 2 + dot + 1, yy + dot // 2, s - dot - 5, c)


def icon_ble(fb, x, y, s, c=1):
    # 下载：方框 + 下箭头 + 底线（比蓝牙符号在 16px 下更好认）
    fb.rect(x, y, s, s, c)
    cx = x + s // 2
    w = max(2, s // 4)
    tip = y + s - 6
    fb.vline(cx, y + 2, tip - y - 2, c)
    fb.line(cx - w, tip - w, cx, tip, c)
    fb.line(cx + w, tip - w, cx, tip, c)
    fb.hline(x + 3, y + s - 3, s - 6, c)


def icon_box(fb, x, y, s, c=1):
    # 空槽位：空心方框
    fb.rect(x, y, s, s, c)
    fb.pixel(x + s // 2, y + s // 2, c)


def icon_light(fb, x, y, s, c=1):
    # 光电：小方块 + 一条发射线 + 圆点
    fb.rect(x, y, s, s, c)
    fb.fill_rect(x + 3, y + 3, s // 4, s // 4, c)
    fb.line(x + 3 + s // 4 + 1, y + s // 2, x + s - 4, y + s // 2, c)
    fb.rect(x + s - 6, y + s // 2 - 2, 4, 4, c)


def icon_info(fb, x, y, s, c=1):
    # 圆圈 + i
    r = s // 2 - 1
    cx, cy = x + s // 2, y + s // 2
    try:
        fb.ellipse(cx, cy, r, r, c, 0)
    except AttributeError:
        fb.rect(cx - r, cy - r, r * 2, r * 2, c)
    fb.fill_rect(cx - max(1, s // 12), cy - s // 4, max(2, s // 6), max(2, s // 6), c)
    fb.fill_rect(cx - max(1, s // 12), cy + 1, max(2, s // 6), s // 3, c)


# 4×7 点阵数字（每行 4 位掩码）：任务格里直接把序号画进方框
_NUM_SEG = (
    (0x6, 0x9, 0x9, 0x9, 0x9, 0x9, 0x6),   # 0
    (0x2, 0x6, 0x2, 0x2, 0x2, 0x2, 0x7),   # 1
    (0x6, 0x9, 0x1, 0x2, 0x4, 0x8, 0xF),   # 2
    (0xF, 0x1, 0x2, 0x1, 0x1, 0x9, 0x6),   # 3
    (0x2, 0x6, 0xA, 0xA, 0xF, 0x2, 0x2),   # 4
    (0xF, 0x8, 0xE, 0x1, 0x1, 0x9, 0x6),   # 5
    (0x6, 0x8, 0xE, 0x9, 0x9, 0x9, 0x6),   # 6
    (0xF, 0x1, 0x2, 0x4, 0x4, 0x4, 0x4),   # 7
    (0x6, 0x9, 0x9, 0x6, 0x9, 0x9, 0x6),   # 8
    (0x6, 0x9, 0x9, 0x7, 0x1, 0x1, 0x6),   # 9
)


def _draw_digits(fb, x, y, s, c, n):
    """在 s×s 区域里居中画数字 n（1~2 位），按行画横线，比逐点点亮快。"""
    txt = str(n)
    w = 4 * len(txt) + (len(txt) - 1)
    ox = x + (s - w) // 2
    oy = y + (s - 7) // 2
    for k in range(len(txt)):
        d = ord(txt[k]) - 48
        if d < 0 or d > 9:
            continue
        rows = _NUM_SEG[d]
        bx = ox + k * 5
        for r in range(7):
            m = rows[r]
            run = -1
            for bit in range(4):
                on = (m >> (3 - bit)) & 1
                if on and run < 0:
                    run = bit
                elif not on and run >= 0:
                    fb.hline(bx + run, oy + r, bit - run, c)
                    run = -1
            if run >= 0:
                fb.hline(bx + run, oy + r, 4 - run, c)


def icon_task_no(n):
    """任务格图标：方框 + 框内任务序号（默认「方框里显示 N」，不再用列表图标）。"""
    def _draw(fb, x, y, s, c=1):
        fb.rect(x, y, s, s, c)
        _draw_digits(fb, x + 1, y + 1, s - 2, c, n)
    return _draw


class Keys:
    def __init__(self):
        self.up = Pin(KEY_UP, Pin.IN, Pin.PULL_UP)
        self.dn = Pin(KEY_DN, Pin.IN, Pin.PULL_UP)
        self.ok = Pin(KEY_OK, Pin.IN, Pin.PULL_UP)
        # 上电 200ms 内不采样，避开 GPIO0/46 的 strapping 判定
        time.sleep_ms(200)
        self._t = {}
        self._last = {}
        self._ok_block = False
        self.last = None

    def _nav(self, name, pressed, now):
        """上下键：首次按下立刻触发一次，按住超过 REPEAT_DELAY 后按 REPEAT_RATE 连发。"""
        if pressed:
            if name not in self._t:
                self._t[name] = now
                self._last[name] = now
                return True
            if (time.ticks_diff(now, self._t[name]) > REPEAT_DELAY and
                    time.ticks_diff(now, self._last[name]) >= REPEAT_RATE):
                self._last[name] = now
                return True
        else:
            if name in self._t:
                del self._t[name]
                self._last.pop(name, None)
        return False

    def flush(self):
        """丢掉所有按键状态（任务被中断后，松手不要误触发确定）。"""
        self._t.clear()
        self._last.clear()
        self._ok_block = True
        beep_off()

    def poll(self):
        """返回 'up' / 'dn' / 'ok' / 'back'（长按确定=返回） 或 None"""
        now = time.ticks_ms()
        if self._nav("up", self.up.value() == 0, now):
            beep("press")
            return "up"
        if self._nav("dn", self.dn.value() == 0, now):
            beep("press")
            return "dn"
        # 确定键长按判定：按下超过 _LONG_MS 立刻返回 back
        if "ok" in self._t and time.ticks_diff(now, self._t["ok"]) > _LONG_MS:
            del self._t["ok"]
            self._ok_block = True
            beep("back")
            return "back"

        if self.ok.value() == 0:                 # 按住中：只记录起点
            if "ok" not in self._t:
                self._t["ok"] = time.ticks_ms()
            return None

        # 已松开：先把“屏蔽一次”的标记清掉（关键，否则 flush 之后那一次按键会被吃掉）
        had = "ok" in self._t
        if had:
            del self._t["ok"]
        if self._ok_block:
            self._ok_block = False
            return None
        if had:
            beep("ok")
            return "ok"
        return None


# ---------------- 通用列表页 ----------------
class ListPage:
    ROWS = 4

    def __init__(self, title, items, on_select=None, footer=None):
        self.title = title
        self.items = items              # 元素：(名称, 回调)
        self.sel = 0
        self.top = 0
        self.on_select = on_select
        self.footer = footer

    def draw(self, oled):
        oled.fill(0)
        oled.rect(0, 0, 128, 64, 0)
        oled.text(self.title, 2, 1, 1)
        oled.hline(0, 11, 128, 1)
        for i in range(self.ROWS):
            idx = self.top + i
            if idx >= len(self.items):
                break
            y = 13 + i * 12
            name = self.items[idx][0]
            if idx == self.sel:
                oled.fill_rect(0, y - 1, 128, 12, 1)
                oled.ctext(name, 3, y, 0)
            else:
                oled.ctext(name, 3, y, 1)
        if self.footer:
            oled.text(self.footer(), 2, 56, 1)
        oled.show()

    def move(self, d):
        n = len(self.items)
        if n == 0:
            return
        self.sel = (self.sel + d) % n
        if self.sel < self.top:
            self.top = self.sel
        elif self.sel >= self.top + self.ROWS:
            self.top = self.sel - self.ROWS + 1


# ---------------- 四宫格图标页（子菜单统一格式：顶部标题栏 + 2×2 图标格） ----------------
class GridView:
    """顶部标题栏（12px 汉字 + 右侧 页码 n/m，下面一条横线，与一级菜单同款），
    下方 2×2 图标格：图标在上、12px 汉字在下，选中整格反白。
    超过 4 项自动分页。
    items 元素：(名称, 图标函数, 回调)"""

    PER = 4

    def __init__(self, items, title=None, right=None, mid=None):
        self.items = items
        self.title = title
        self.right = right
        self.mid = mid
        self.sel = 0

    def draw(self, oled):
        oled.fill(0)
        n = len(self.items)
        page = self.sel // self.PER
        top = 0
        if self.title or self.right:
            if self.title:
                oled.ctext(self.title, 2, 0, 1, 12)
            if self.right:
                # right 可以是字符串，也可以是函数：函数每次绘制都重新求值，
                # 主菜单右上角的 "BLE ON/OFF" 才能跟着蓝牙开关实时变，不必重启。
                _r = self.right() if callable(self.right) else self.right
                if _r:
                    rw = oled.cwidth(_r, 12)
                    oled.ctext(_r, 121 - rw, 0, 1, 12)
            if self.mid:
                _m = self.mid() if callable(self.mid) else self.mid
                if _m:
                    mw = oled.cwidth(_m, 12)
                    oled.ctext(_m, 64 - mw // 2, 0, 1, 12)
            pgs = (n + self.PER - 1) // self.PER
            if pgs > 1:
                s = "%d/%d" % (page + 1, pgs)
                oled.text(s, 111, 1, 1)
            oled.hline(0, 11, 128, 1)
            top = 12
        ch = (64 - top) // 2
        isz = ch - 13
        for i in range(self.PER):
            idx = page * self.PER + i
            if idx >= n:
                break
            x0 = (i % 2) * 64
            y0 = top + (i // 2) * ch
            on = (idx == self.sel)
            if on:
                oled.fill_rect(x0, y0, 64, ch, 1)
            it = self.items[idx]
            name, icon, _cb = it[0], it[1], it[2]
            sub = it[3] if len(it) > 3 else None
            col = 0 if on else 1
            if icon is None:
                # 纯文字格：任务备注放在格子正中（原来这里是 图标 + “任务N” 两行）
                w = oled.cwidth(name, 12)
                ty = y0 + (ch - 12) // 2
                if sub:
                    oled.ctext(name, x0 + (64 - w) // 2, y0 + 1, col, 12)
                    w2 = oled.cwidth(sub, 12)
                    oled.ctext(sub, x0 + (64 - w2) // 2, y0 + 14, col, 12)
                else:
                    oled.ctext(name, x0 + (64 - w) // 2, ty, col, 12)
            else:
                icon(oled, x0 + (64 - isz) // 2, y0, isz, col)
                w = oled.cwidth(name, 12)
                oled.ctext(name, x0 + (64 - w) // 2, y0 + isz, col, 12)
        oled.show()

    def move(self, d):
        n = len(self.items)
        if n:
            self.sel = (self.sel + d) % n

    def draw_right(self, oled):
        """只重画右上角那块（BLE ON/OFF），不整页 fill，所以不闪屏。

        菜单没有动画，空闲时以前一次重绘都不做，右上角那串状态和
        “断开后补广播”就一直没人推动。空闲 tick 里调这个。
        """
        if not self.right:
            return
        try:
            _r = self.right() if callable(self.right) else self.right
        except Exception:
            return
        if not _r:
            return
        try:
            # 分页 "n/m" 最左到 x=55（3 字符），从 76 开始擦不会碰它
            oled.fill_rect(76, 0, 46, 11, 0)
            rw = oled.cwidth(_r, 12)
            oled.ctext(_r, 121 - rw, 0, 1, 12)
            oled.show()
        except Exception:
            pass


class MsgPage:
    def __init__(self, lines):
        self.lines = lines

    def draw(self, oled):
        oled.fill(0)
        y = 4
        for ln in self.lines:
            oled.ctext_c(ln, y)
            y += 13
        oled.show()


# ---------------- 主程序 ----------------
BLE_DBG_FILE = "/ble_dbg.txt"


def ble_dbg_on():
    """调试广播开关：/ble_dbg.txt 里是 "1" 才算开；文件不存在 = 关（比赛默认）。"""
    try:
        f = open(BLE_DBG_FILE)
        v = f.read()
        f.close()
        return v.strip() == "1"
    except Exception:
        return False


def set_ble_dbg(v):
    """开/关蓝牙调试广播，状态写进 flash，重启后保持。"""
    try:
        f = open(BLE_DBG_FILE, "w")
        f.write("1" if v else "0")
        f.close()
    except Exception:
        pass
    try:
        import ble_repl
        ble_repl._debug = False
        if v:
            # 起完整服务（广播 + 后台 REPL 线程），不是只 start()
            ble_repl.start_service()
            # 装全局 print 双写：菜单里打开蓝牙后，任务/驱动的 print 也要能进
            # 蓝牙串口。以前只有 boot.py 的开机分支装，从菜单开的那条路漏了，
            # 电脑端因此一个字都收不到。
            try:
                ble_repl.install_print_tee()
            except Exception:
                pass
        else:
            ble_repl.stop()
    except Exception:
        pass


def _ble_pick(v):
    set_ble_dbg(v)
    beep("done")


def ble_page():
    """系统设置 → 蓝牙调试：比赛前一键关掉，开机就不再初始化蓝牙。"""
    return GridView([
        ("打开", icon_ble, (lambda: _ble_pick(True))),
        ("关闭", icon_info, (lambda: _ble_pick(False))),
    ], "蓝牙调试", "当前" + ("开" if ble_dbg_on() else "关"))


def _ble_state():
    """标题栏右侧状态：ON=有设备连着，--=在广播但没人连，OFF=蓝牙没开。

    以前直接读 _adv_ok（广播标志），只要广播着就一直 ON ——
    米思齐那边断开后屏幕还显示 ON，看起来像没断干净。
    """
    try:
        import ble_repl
    except Exception:
        return "--"
    try:
        if not getattr(ble_repl, "_adv_ok", False):
            return "OFF"
        return "ON" if ble_repl.is_connected() else "--"
    except Exception:
        return "--"


def ble_download():
    """蓝牙下载模式：广播 + 服务。

    进页面先显示等待提示，电脑配对上立即改显“蓝牙已配对”；
    长按 D46 或 20 秒无人连接自动退出。退出后不关广播 ——
    电脑那条链路还连着的话可以继续收 print，比赛前用「蓝牙调试」关。
    """
    try:
        import ble_repl
    except Exception as e:
        return MsgPage(["没找到 ble_repl.py", "把脚本放进板子根目录", str(e)[:20]])

    def _show(linked):
        try:
            if linked:
                MsgPage(["蓝牙已配对", ble_repl._name or "LETU-xxxx", "下载完自动返回"]).draw(oled)
            else:
                MsgPage(["蓝牙下载模式", "等电脑连接", ble_repl._name or "LETU-xxxx", "长按D46退出"]).draw(oled)
        except Exception:
            pass

    def _show_done():
        try:
            MsgPage(["上传完成", "程序已在运行", "蓝牙保持连接"]).draw(oled)
        except Exception:
            pass

    # 先把页面画出来再去开蓝牙：start() 首次要等 2 秒广播才真出包，
    # 先画图的话点是秒进，不会给人"点了没反应"的感觉。
    _show(False)
    try:
        if not ble_repl.start_service():
            time.sleep_ms(500)
            ble_repl.start_service()
        ble_repl.install_print_tee()
    except Exception:
        pass
    _show(False)
    ok_pin = Pin(KEY_OK, Pin.IN, Pin.PULL_UP)
    # 页面状态跟着连动：电脑连上就显示"蓝牙已配对"，断开回"等电脑连接"；
    # 程序传完（Ctrl-D 收到、main.py 跑起来）自动退回菜单，蓝牙不停。
    # 长按 D46 只是手动退出这一页，同样不关蓝牙 —— 关蓝牙只有两条路：
    # 米思齐页面点「断开」，或菜单「系统设置 → 蓝牙调试 → 关闭」。
    shown = False
    svc_was_on = bool(getattr(ble_repl, "_svc_on", False))
    while True:
        try:
            if getattr(ble_repl, "_upload_done", False):
                ble_repl._upload_done = False
                # 不再先画"上传完成"再等 700ms：来回切屏反而不流畅，
                # 直接退回四宫格，光标落在左上角「运行任务」。
                try:
                    pages["prog"].sel = 0
                except Exception:
                    pass
                break
            # 电脑点了「断开」：板子那边已经收掉广播和连接，这页也别再挂着
            _on = bool(getattr(ble_repl, "_svc_on", False))
            if _on:
                svc_was_on = True
            elif svc_was_on:
                # 必须是"开过又变关"才算用户断开；启动本来就失败的情况不能秒退
                break
            conn = ble_repl.is_connected()
            if conn != shown:
                shown = conn
                _show(conn)
            if ok_pin.value() == 0:
                time.sleep_ms(600)
                if ok_pin.value() == 0:
                    break
        except Exception:
            break
        time.sleep_ms(60)
    return None


def _bt_mac():
    """蓝牙 MAC 后两字节，显示成 LETU_xxxx（和米思齐里认板子用的名字一致）。"""
    try:
        import bluetooth
        b = bluetooth.BLE()
        try:
            if not b.active():
                b.active(True)
        except Exception:
            pass
        m = b.config("mac")
        return "LETU_%02X%02X" % (m[4], m[5])
    except Exception:
        pass
    try:
        import machine
        u = machine.unique_id()
        return "LETU_%02X%02X" % (u[4], u[5])
    except Exception:
        return "LETU_----"


def sys_info():
    import os, sys, gc
    free = 0
    try:
        st = os.statvfs("/")
        free = (st[1] * st[3]) // 1024
    except Exception:
        pass
    heap = gc.mem_free() + gc.mem_alloc()
    # N8R2 = 8MB flash + 512KB SRAM + 2MB PSRAM；固件开了 spiram_sx，堆就落在 PSRAM
    if heap > 900 * 1024:
        ram = "Flash8M PSRAM%dk" % (heap // 1024)
    else:
        ram = "Flash8M RAM%dk" % (heap // 1024)
    return MsgPage(["LetuRobot S3 N8R2",
                    ram,
                    _bt_mac(),
                    "余量 %dKB" % free])


GYRO_ADDRS = (0x68, 0x69)
GYRO_WHO = {0x68: "MPU6050/6050", 0x70: "MPU6500", 0x71: "MPU6500b",
            0x98: "ICM20689", 0xEA: "ICM20948"}


def gyro_test():
    """陀螺仪自检：扫描 0x68/0x69，读 WHO_AM_I(0x75)，再读温度寄存器验证 I2C 数据通路。"""
    hit = None
    for a in GYRO_ADDRS:
        try:
            who = i2c.readfrom_mem(a, 0x75, 1)[0]
            hit = (a, who)
            break
        except Exception:
            continue
    if not hit:
        try:
            lst = i2c.scan()
            txt = "总线 " + " ".join("0x%02X" % a for a in lst[:3])
        except Exception:
            txt = "扫描失败"
        return MsgPage(["没找到陀螺仪", txt, "查芯片型号或供电"])
    a, who = hit
    name = GYRO_WHO.get(who, "未知芯片")
    line = "who=0x%02X" % who
    try:
        raw = i2c.readfrom_mem(a, 0x41, 2)
        t = ((raw[0] << 8) | raw[1]) / 340.0 + 36.53
        line = "温度 %.1fC" % t
    except Exception:
        line = "读温度失败"
    return MsgPage(["陀螺仪 OK @0x%02X" % a, name, line])


def _letu():
    """C 层传感模块（usermod/letu）。拿不到就返回 None，页面走报错分支。"""
    try:
        import letu
        return letu
    except Exception:
        return None


def _letu_sensor_up(letu):
    """确保 core0 那个 5ms 采样任务在跑。

    采样任务由“编码器初始化”连带启动（letu.enc() 内部 enc_init_once），
    光调 gyro_init 只是写寄存器 + 标定，没这个任务 yaw 永远不动。"""
    try:
        letu.enc(1)
    except Exception:
        try:
            letu.enc_reset()
        except Exception:
            pass


def _grid2x2(y0=14):
    """四宫格：中间一竖一横。y0 = 标题栏分隔线下面第一行（默认 14）。"""
    oled.vline(63, y0, 64 - y0, 1)
    oled.hline(0, y0 + (64 - y0) // 2, 128, 1)


def _cell_xy(i, y0=14):
    """第 i 格（0 左上 / 1 右上 / 2 左下 / 3 右下）里文字的起始坐标。"""
    return (2 if i % 2 == 0 else 66), (y0 + 1 if i < 2 else y0 + 1 + (64 - y0) // 2)


def _title(left, right=""):
    """统一标题栏：左边标题、右边小字，下方一条分隔线。右边按真实像素宽贴右。"""
    oled.ctext(left, 2, 0, 1, 12)
    if right:
        x = 126 - oled.cwidth(right, 12)      # 汉字 12px、ASCII 6px，不能按字符数算
        if x < 2:
            x = 2
        oled.ctext(right, x, 0, 1, 12)
    oled.hline(0, 13, 128, 1)


def _cal_flash(group):
    """直接从 flash 的 /light_cal.json 读某组标定，返回 [[lo,hi] x4]。

    不走 motorrun 的内存副本，保证屏幕上 H/L 就是上次校准存进 flash 的那一对值；
    读不到（没校准过）就退回 0~4095。"""
    try:
        import json
        with open("/light_cal.json") as f:
            d = json.load(f)
        c = d["cal"]["B" if group else "A"]
        if len(c) >= 4:
            return [[int(c[i][0]), int(c[i][1])] for i in range(4)]
    except Exception:
        pass
    return [[0, 4095] for _ in range(4)]


def enc_test():
    """内置测试 → 编码器：M1~M4 编码值四宫格实时显示。确定键清零，长按返回。"""
    lu = _letu()
    if lu is None:
        return MsgPage(["没有 letu 模块", "固件不对"])
    _letu_sensor_up(lu)
    try:
        lu.enc_reset()               # 进页面先归零，学生看的是“从进页面起转了多少”
    except Exception:
        pass
    while True:
        key = KEYS.poll() if KEYS else None
        if key == "back":
            return None
        if key == "ok":
            try:
                lu.enc_reset()
                beep("press")
            except Exception:
                pass
        try:
            enc = lu.enc4()
        except Exception:
            enc = (0, 0, 0, 0)
        oled.fill(0)
        tag = "OK清零"
        try:                              # 标题右角显示上一次原地转角的结果：实际/目标 [E退出码]
            td = lu.enc_turn_diag()
            if td[3] >= 0:
                tag = ("" if td[3] == 0 else "E%d " % td[3]) + "%d/%d" % (td[1], td[0])
        except Exception:
            pass
        _title("编码器", tag)
        _grid2x2()
        for i in range(4):
            cx, cy = _cell_xy(i)
            oled.text("M%d" % (i + 1), cx + 24, cy + 3, 1)      # 标签在格内水平居中
            s = "%d" % enc[i]
            if len(s) > 7:           # 7 位以上右截断，保证不越格
                s = s[-7:]
            oled.ctext(s, cx + (60 - len(s) * 6) // 2, cy + 13, 1, 12)
        oled.show()
        time.sleep_ms(60)


def _cal_save(group, cal):
    """把某组标定写回 /light_cal.json（thr 原样保留），并让 motorrun 的内存副本同步。"""
    try:
        import json
        try:
            with open("/light_cal.json") as f:
                d = json.load(f)
        except Exception:
            d = {}
        if "cal" not in d:
            d["cal"] = {"A": [[0, 4095] for _ in range(4)], "B": [[0, 4095] for _ in range(4)]}
        d["cal"]["B" if group else "A"] = [[int(cal[i][0]), int(cal[i][1])] for i in range(4)]
        with open("/light_cal.json", "w") as f:
            json.dump(d, f)
        try:
            import motorrun
            motorrun._load()
        except Exception:
            pass
        return True
    except Exception:
        return False


def _sel_text(x, y, s, on):
    """画一小段值，on 时反白（表示当前光标停在这一项上）。"""
    w = len(s) * 6
    if on:
        oled.fill_rect(x - 1, y + 1, w + 2, 10, 1)
        oled.ctext(s, x, y, 0, 12)
    else:
        oled.ctext(s, x, y, 1, 12)


def _param_box(cx, cy, label, val, on, editing):
    """参数格：上行标签、下行数值；on=选中画外框，editing=数值反白。"""
    w = 62
    if on:
        oled.rect(cx, cy, w, 24, 1)
    lw = oled.cwidth(label, 12)
    oled.ctext(label, cx + (w - lw) // 2, cy + 1, 1, 12)
    s = "%d" % val
    sw = len(s) * 6
    x = cx + (w - sw) // 2
    if editing:
        oled.fill_rect(x - 2, cy + 11, sw + 4, 12, 1)
        oled.ctext(s, x, cy + 11, 0, 12)
    else:
        oled.ctext(s, x, cy + 11, 1, 12)


def light_view(group=0):
    """A/B 组光值四宫格：实时归一化值 + 可编辑的 最大值 H / 最小值 L。

    上下键在 4 个 H 和 4 个 L（共 8 项）之间移动光标；单击确定进入编辑，
    编辑中上下键每次 ±100（值域 0~3500），再单击确定写回 /light_cal.json；长按返回。"""
    lu = _letu()
    if lu is None:
        return MsgPage(["没有 letu 模块", "固件不对"])
    _letu_sensor_up(lu)
    page = 1 if group else 0
    cal = _cal_flash(page)
    sel = 0
    edit = False
    while True:
        key = KEYS.poll() if KEYS else None
        if key == "back":
            if edit:
                edit = False
            else:
                return None
        elif key == "up" or key == "dn":
            d = -1 if key == "up" else 1
            if edit:
                i = sel // 2
                k = 1 if (sel % 2 == 0) else 0   # 偶数项是最大值 H(cal[i][1])
                v = cal[i][k] + d * 100
                if v < 0:
                    v = 0
                elif v > 3500:
                    v = 3500
                cal[sel // 2][k] = v
            else:
                sel = (sel + d) % 8
        elif key == "ok":
            if edit:
                edit = False
                if _cal_save(page, cal):
                    beep("done")
                else:
                    beep("back")
            else:
                edit = True
        try:
            raw = lu.light4(page)
        except Exception:
            raw = (-1, -1, -1, -1)
        oled.fill(0)
        _title("光电 %s组" % ("A" if page == 0 else "B"), "OK存" if edit else "OK改")
        _grid2x2()
        for i in range(4):
            cx, cy = _cell_xy(i)
            oled.text("%s%d" % ("AB"[page], i + 1), cx, cy + 1, 1)
            r = raw[i]
            lo, hi = cal[i]
            span = hi - lo
            if r < 0:
                nv = -1
            elif span <= 0:
                nv = 0
            else:
                nv = int((r - lo) * 100 // span)
                if nv < 0:
                    nv = 0
                elif nv > 100:
                    nv = 100
            s = "--" if nv < 0 else "%d" % nv
            oled.ctext(s, cx + 59 - len(s) * 6, cy + 1, 1, 12)
            hs = "H%d" % hi
            ls = "L%d" % lo
            _sel_text(cx, cy + 12, hs, sel == i * 2)
            _sel_text(cx + 62 - len(ls) * 6, cy + 12, ls, sel == i * 2 + 1)
        oled.show()
        time.sleep_ms(80)


def cal_page(group):
    """A/B 组校准：四宫格 —— 1 前后退、2 左右摆、3 速度、4 时间。

    上下键移光标；在 1/2 上单击确定＝选这种模式立刻校准；
    在 3/4 上单击确定进入数值编辑，编辑中上下调值，再确定＝用当前参数开跑。
    速度 0~40 步 5（A 组默认 15、B 组默认 0），时间 0~1000ms 步 100（默认 500）。长按返回。"""
    lu = _letu()
    if lu is None:
        return MsgPage(["没有 letu 模块", "固件不对"])
    try:
        import motorrun
    except Exception:
        return MsgPage(["没有 motorrun", "固件不对"])
    name = "A" if group == 0 else "B"
    spd = 15 if group == 0 else 0
    tms = 500
    mode = 0                      # 0 前后退 / 1 左右摆
    sel = 0                       # 0 前后退 / 1 左右摆 / 2 速度 / 3 时间
    edit = False

    def _run(md):
        MsgPage(["%s组校准中" % name, "前后退" if md == 0 else "左右摆", "请勿触碰"]).draw(oled)
        try:
            lo, hi = motorrun.CalLightSensor(md, spd, tms, group)
        except Exception as e:
            MsgPage(["校准失败", str(e)[:16]]).draw(oled)
            time.sleep_ms(1500)
            return
        try:
            lu.stop()
        except Exception:
            pass
        beep("done")
        MsgPage(["%s组完成" % name,
                 "min %d~%d" % (min(lo), max(lo)),
                 "max %d~%d" % (min(hi), max(hi))]).draw(oled)
        time.sleep_ms(1800)

    while True:
        key = KEYS.poll() if KEYS else None
        if key == "back":
            if edit:
                edit = False
            else:
                try:
                    lu.stop()
                except Exception:
                    pass
                return None
        elif key == "up" or key == "dn":
            d = -1 if key == "up" else 1
            if edit:
                if sel == 2:
                    spd += d * 5
                    if spd < 0:
                        spd = 0
                    elif spd > 40:
                        spd = 40
                else:
                    tms += d * 100
                    if tms < 0:
                        tms = 0
                    elif tms > 1000:
                        tms = 1000
            else:
                sel = (sel + d) % 4
        elif key == "ok":
            if edit:
                edit = False          # 只退出调整，不启动校准；校准靠选模式那两格
            elif sel == 2 or sel == 3:
                edit = True
            else:
                mode = 0 if sel == 0 else 1
                _run(mode)
        oled.fill(0)
        _title("%s组校准" % name, "OK开始" if edit else "OK改")
        _grid2x2()
        cx, cy = _cell_xy(0)
        if sel == 0:
            oled.rect(cx, cy, 62, 24, 1)
        lw = oled.cwidth("前后退", 12)
        oled.ctext("前后退", cx + (62 - lw) // 2, cy + 6, 1, 12)
        if mode == 0:
            oled.fill_rect(cx + 2, cy + 2, 3, 3, 1)
        cx, cy = _cell_xy(1)
        if sel == 1:
            oled.rect(cx, cy, 62, 24, 1)
        lw = oled.cwidth("左右摆", 12)
        oled.ctext("左右摆", cx + (62 - lw) // 2, cy + 6, 1, 12)
        if mode == 1:
            oled.fill_rect(cx + 2, cy + 2, 3, 3, 1)
        cx, cy = _cell_xy(2)
        _param_box(cx, cy, "速度", spd, sel == 2, edit and sel == 2)
        cx, cy = _cell_xy(3)
        _param_box(cx, cy, "时间", tms, sel == 3, edit and sel == 3)
        oled.show()
        time.sleep_ms(50)


def light_menu():
    """内置测试 → 光电：二级四宫格（A/B 组校准、A/B 组光值）。"""
    lu = _letu()
    if lu is None:
        return MsgPage(["没有 letu 模块", "固件不对"])
    return GridView([
        ("A组校准", icon_data, lambda: cal_page(0)),
        ("A组光值", icon_light, lambda: light_view(0)),
        ("B组校准", icon_data, lambda: cal_page(1)),
        ("B组光值", icon_light, lambda: light_view(1)),
    ], "光电测试", lambda: "BLE " + _ble_state())

_MDIR_FILE = "/motor_dir.json"


def _mdir_load(which=0):
    """轮子方向：0=正向 1=反向（和 motorrun._dir_load 同一个字段、同一套默认值）。
    which 0=左轮(M1/M3) 默认正向、1=右轮(M2/M4) 默认反向（镜像安装，这样两轮一起前进）。"""
    try:
        import json
        with open(_MDIR_FILE) as f:
            d = json.load(f)
        return 1 if d.get("left" if which == 0 else "right", 1 if which else 0) else 0
    except Exception:
        return 1 if which else 0


def _mdir_apply(lu, lrev, rrev):
    """下发左右轮方向（编码计数符号一起翻），并把两侧状态写进 flash。"""
    try:
        # 反向标记 rev = 1 - dir，左右完全对称：rev=1 -> dir=0，编码符号 -1
        lu.dir(1, 0 if lrev else 1)
        lu.dir(3, 0 if lrev else 1)
        lu.dir(2, 0 if rrev else 1)
        lu.dir(4, 0 if rrev else 1)
        lu.enc_sign(1, -1 if lrev else 1)
        lu.enc_sign(3, -1 if lrev else 1)
        lu.enc_sign(2, -1 if rrev else 1)
        lu.enc_sign(4, -1 if rrev else 1)
    except Exception:
        pass
    try:
        import json
        with open(_MDIR_FILE, "w") as f:
            json.dump({"left": 1 if lrev else 0, "right": 1 if rrev else 0}, f)
    except Exception:
        pass


def motor_menu():
    """内置测试 → 马达：四宫格只画前两格 —— 1 右轮方向、2 运动测试。

    光标停格1 时单击确定＝本页直接改方向（不跳页），上下键切正向/反向并立刻存 flash，
    再单击确定退出改动；格2 确定＝进运动测试。上下键移光标，长按返回。"""
    lrev = _mdir_load(0)
    rrev = _mdir_load(1)
    sel = 0
    edit = False
    while True:
        oled.fill(0)
        _title("马达", "OK改" if edit else "OK进")
        _grid2x2()
        cx, cy = _cell_xy(0)
        if sel == 0:
            oled.rect(cx, cy, 62, 24, 1)
        s = "右轮反向" if rrev else "右轮正向"
        w = oled.cwidth(s, 12)
        x = cx + (62 - w) // 2
        if edit:
            oled.fill_rect(x - 2, cy + 7, w + 4, 15, 1)
            oled.ctext(s, x, cy + 6, 0, 12)
        else:
            oled.ctext(s, x, cy + 6, 1, 12)
        cx2, cy2 = _cell_xy(1)
        if sel == 1:
            oled.rect(cx2, cy2, 62, 24, 1)
        lw = oled.cwidth("运动测试", 12)
        oled.ctext("运动测试", cx2 + (62 - lw) // 2, cy2 + 6, 1, 12)
        oled.show()
        key = KEYS.poll() if KEYS else None
        if key == "back":
            if edit:
                edit = False
            else:
                return None
        elif key == "up" or key == "dn":
            if edit:
                rrev = 0 if rrev else 1
                _mdir_apply(_letu(), _mdir_load(0), rrev)
                beep("press")
            else:
                sel = 1 - sel
        elif key == "ok":
            if sel == 0:
                edit = not edit
            else:
                motor_test()
        time.sleep_ms(50)

def motor_test():
    """内置测试 → 马达 → 运动测试：四宫格速度条，0→100→0→-100→0 循环。

    进页面先停在 0（提示悬空），单击确定开始跑；跑起来后单击确定=速度归 0 重来，长按返回。"""
    lu = _letu()
    if lu is None:
        return MsgPage(["没有 letu 模块", "固件不对"])
    _mdir_apply(lu, _mdir_load(0), _mdir_load(1))
    spd = 0
    step = 4
    ph = 0          # 0 正向升 / 1 正向降 / 2 反向升 / 3 反向降
    run = False
    try:
        while True:
            key = KEYS.poll() if KEYS else None
            if key == "back":
                break
            if key == "ok":
                if run:
                    spd = 0
                    ph = 0
                else:
                    run = True
                    beep("press")
            if run:
                if ph == 0:
                    spd += step
                    if spd >= 100:
                        spd = 100
                        ph = 1
                elif ph == 1:
                    spd -= step
                    if spd <= 0:
                        spd = 0
                        ph = 2
                elif ph == 2:
                    spd -= step
                    if spd <= -100:
                        spd = -100
                        ph = 3
                else:
                    spd += step
                    if spd >= 0:
                        spd = 0
                        ph = 0
            else:
                spd = 0
            for m in range(1, 5):
                try:
                    lu.motor(m, spd)
                except Exception:
                    pass
            oled.fill(0)
            _title("马达测试", "%d%%" % spd if run else "OK开始")
            _grid2x2()
            for i in range(4):
                cx, cy = _cell_xy(i)
                oled.text("M%d" % (i + 1), cx, cy + 1, 1)
                vs = "%d" % spd
                oled.ctext(vs, cx + 62 - len(vs) * 6, cy + 1, 1, 12)
                bx = cx + 2
                bw = 58
                mid = bx + bw // 2
                by = cy + 11
                oled.rect(bx, by, bw, 6, 1)
                oled.vline(mid, by, 6, 1)          # 中间 0 刻度
                w = (spd if spd >= 0 else -spd) * (bw // 2) // 100
                if w > 0:
                    if spd > 0:
                        oled.fill_rect(mid + 1, by + 1, w, 4, 1)
                    else:
                        oled.fill_rect(mid - w, by + 1, w, 4, 1)
            oled.show()
            time.sleep_ms(50)
    finally:
        try:
            lu.stop()                             # 不管怎么退出，四路一律刹停
        except Exception:
            pass
    return None

def gyro_yaw():
    """内置测试 → 陀螺仪：直接用固件 C 层的 letu.yaw()。

    C 侧 core0 5ms 采样任务里读 MPU6050，做了“上电 500 次静态标定 + 静止自动零偏修正”，
    所以这里不要自己读 I2C 积分（那样没零偏、必然猛漂）。
    进页面先 gyro_init 标定一次（约 0.5s，板子要保持不动）；确定键归零，长按返回。"""
    letu = _letu()
    if letu is None:
        return MsgPage(["没有 letu 模块", "固件不对", "刷 LetuRobot 固件"])
    _letu_sensor_up(letu)
    inv = gyro_flipped()
    try:
        letu.auto_bias(True)
        r = letu.gyro_init(inv)
    except Exception as e:
        return MsgPage(["陀螺仪初始化失败", str(e)[:20]])
    if r != 0:
        return MsgPage(["陀螺仪没响应", "code %d" % r, "查 0x68 接线/供电"])
    letu.yaw_reset(0.0)
    import math
    while True:
        t0 = time.ticks_ms()          # 固定节拍起点：本页与「看Yaw」刷新间隔一致
        key = KEYS.poll() if KEYS else None
        if key == "back":
            return None
        if key == "ok":
            letu.yaw_reset(0.0)
        yaw = letu.yaw()
        ax, ay, az = letu.acc()
        tp = letu.temp()
        # 加速度反算姿态角（度）。本板 MPU6050 贴装在底面，平放时 az≈-1g，
        # 所以 roll 用 -az 做分母，平放才显示 0 而不是 180。
        pitch = math.atan2(-ax, math.sqrt(ay * ay + az * az)) * 57.2958
        roll = math.atan2(ay, -az) * 57.2958
        oled.fill(0)
        oled.ctext("MPU6050", 2, 0, 1, 12)
        oled.hline(0, 13, 128, 1)
        oled.ctext("PIT %6.1f" % pitch, 2, 15, 1, 12)
        oled.ctext("ROL %6.1f" % roll, 2, 27, 1, 12)
        oled.ctext("YAW %6.1f" % yaw, 2, 39, 1, 12)
        oled.ctext("TMP %6.1f" % tp, 2, 51, 1, 12)
        oled.show()
        _yaw_tick(t0)


def calib_bias():
    """修改数据 → 陀螺仪 → 零偏校准：静止放好再按，重测 500 次（≈0.5s）。"""
    letu = _letu()
    if letu is None:
        return MsgPage(["没有 letu 模块"])
    _letu_sensor_up(letu)
    try:
        r = letu.gyro_bias_update()
        b = letu.gyro_bias()
    except Exception as e:
        return MsgPage(["校准失败", str(e)[:20]])
    if r != 0:
        return MsgPage(["校准失败", "code %d" % r, "陀螺仪没响应"])
    letu.yaw_reset(0.0)
    beep("done")
    p = MsgPage(["零偏已校准", "z %.3f deg/s" % b[2], "1 秒后返回"])
    p.draw(oled)
    time.sleep_ms(1000)
    return None


def show_yaw():
    """修改数据 → 陀螺仪 → 看Yaw：大字显示积分偏航角（度），确定归零，长按返回。"""
    letu = _letu()
    if letu is None:
        return MsgPage(["没有 letu 模块"])
    _letu_sensor_up(letu)
    inv = gyro_flipped()
    try:
        letu.auto_bias(True)
        r = letu.gyro_init(inv)
    except Exception as e:
        return MsgPage(["陀螺仪初始化失败", str(e)[:20]])
    if r != 0:
        return MsgPage(["陀螺仪没响应", "code %d" % r])
    letu.yaw_reset(0.0)
    tag = "倒置" if inv else "正装"
    while True:
        t0 = time.ticks_ms()          # 与内置测试「陀螺仪」同一固定节拍
        key = KEYS.poll() if KEYS else None
        if key == "back":
            return None
        if key == "ok":
            letu.yaw_reset(0.0)
        yaw = letu.yaw()
        gz = letu.gyro_z()
        oled.fill(0)
        oled.ctext_c("确定清零 长按返回", 0, 1, 12)
        oled.ctext(tag, 100, 20, 1, 12)      # 右上角标当前方向，方便一眼确认设置有没有生效
        oled.hline(0, 13, 128, 1)
        oled.ctext("YAW", 2, 20, 1, 12)
        oled.ctext("%.1f" % yaw, 52, 20, 1, 12)
        oled.ctext("GZ", 2, 42, 1, 12)
        oled.ctext("%.2f" % gz, 52, 42, 1, 12)
        oled.show()
        _yaw_tick(t0)


FLIP_FILE = "/gyro_flip.txt"
_FLIP = True           # 文件读不到时的兜底：本车默认倒置（gyro_invert(1)）


def gyro_flipped():
    """陀螺仪是否倒装（板子装反时 Z 轴方向相反）。修改数据 → 陀螺倒置 里选，存 /gyro_flip.txt。"""
    global _FLIP
    try:
        f = open(FLIP_FILE)
        s = f.read()
        f.close()
        _FLIP = s.strip() == "1"
    except Exception:
        pass                   # 读不到就沿用上次的值，不要一声不响退回“正装”
    return _FLIP


def set_flip(v):
    global _FLIP
    _FLIP = bool(v)
    try:
        f = open(FLIP_FILE, "w")
        f.write("1" if v else "0")
        f.close()                  # 必须 close，否则下次读到的还是旧值
    except Exception:
        pass
    beep("ok")


def flip_page():
    """修改数据 → 陀螺倒置：两格选，标题右边显示当前状态。"""
    cur = gyro_flipped()
    return GridView([
        ("正装", icon_box, (lambda: _flip_pick(False))),
        ("倒置", icon_box, (lambda: _flip_pick(True))),
    ], "陀螺仪方向", "当前" + ("倒置" if cur else "正装"))


def _flip_pick(v):
    set_flip(v)
    letu = _letu()
    if letu:
        try:
            letu.gyro_invert(v)         # s_gz_inv = 是否倒置：正装 False(yaw=-raw) / 倒置 True(yaw=+raw)
            letu.yaw_reset(0.0)
        except Exception:
            pass
    return gyro_page()             # 重画一页，标题上的“当前…”立刻跟着变


def gyro_page():
    """修改数据 → 陀螺仪：装法（正装/倒置）+ 零偏校准 + 看偏航角 Yaw。

    全部落到 C 层：倒置改 s_gz_inv，校准调 gyro_bias_update()，
    和 Mixly 里 letu 陀螺仪积木用的是同一套零偏，不会两套数打架。"""
    cur = gyro_flipped()
    return GridView([
        ("正装", icon_box, (lambda: _flip_pick(False))),
        ("倒置", icon_box, (lambda: _flip_pick(True))),
        ("零偏校准", icon_data, calib_bias),
        ("看Yaw", icon_info, show_yaw),
    ], "陀螺仪", "当前" + ("倒置" if cur else "正装"))


SPD_FILE = "/motor_tune.json"
CON_FILE = "/contrast.txt"


def _spd_get():
    try:
        import json
        with open(SPD_FILE) as f:
            return max(0, min(40, int(json.load(f).get("dead", 20))))
    except Exception:
        return 20


def spd_page():
    """修改数据 → 起步速度：0~40 的最小 PWM 补偿，上下每阶 5，确定存 flash，长按返回。"""
    v = _spd_get()
    while True:
        oled.fill(0)
        _title("起步速度", "OK存")
        oled.ctext_c("%d" % v, 16, 1, 16)
        oled.show()
        key = KEYS.poll() if KEYS else None
        if key == "back":
            return None
        if key == "up" or key == "dn":
            v += -5 if key == "up" else 5
            if v < 0:
                v = 0
            elif v > 40:
                v = 40
            beep("press")
        elif key == "ok":
            try:
                import json
                with open(SPD_FILE, "w") as f:
                    json.dump({"dead": v}, f)
            except Exception:
                pass
            try:
                import motorrun
                motorrun.reload_tune()
            except Exception:
                pass
            beep("done")
        time.sleep_ms(60)


def _con_get():
    try:
        f = open(CON_FILE)
        s = f.read()
        f.close()
        return max(0, min(255, int(s.strip())))
    except Exception:
        return 0x7F


def contrast_page():
    """系统设置 → 对比度：0~255 每阶 10，改一下立刻生效，确定存 flash，长按返回。"""
    v = _con_get()
    while True:
        oled.fill(0)
        _title("屏幕对比度", "OK存")
        oled.ctext_c("%d" % v, 16, 1, 16)
        oled.ctext_c("上下改 确定存", 40, 1, 12)
        oled.show()
        key = KEYS.poll() if KEYS else None
        if key == "back":
            return None
        if key == "up" or key == "dn":
            v += -10 if key == "up" else 10
            if v < 0:
                v = 0
            elif v > 255:
                v = 255
            try:
                oled.contrast(v)
            except Exception:
                pass
            beep("press")
        elif key == "ok":
            try:
                f = open(CON_FILE, "w")
                f.write("%d" % v)
                f.close()
            except Exception:
                pass
            beep("done")
        time.sleep_ms(60)

VOL_NAMES = ("无声", "小声", "中声", "大声")


def set_vol(v):
    """设置蜂鸣器音量并落盘，当场用新音量响一声当试听。"""
    global VOL
    VOL = max(0, min(3, v))
    save_vol()
    beep("ok")
    return None


def vol_page():
    """系统设置 → 声音：四档音量，当前档在标题栏右侧显示。"""
    items = []
    for i in range(4):
        items.append((VOL_NAMES[i], icon_test, (lambda v=i: set_vol(v))))
    return GridView(items, "音量", "当前" + VOL_NAMES[VOL])


def i2c_scan():
    found = []
    for a in range(0x08, 0x78):
        try:
            i2c.readfrom(a, 1)
            found.append("0x%02X" % a)
        except Exception:
            pass
    lines = ["I2C 扫描"] + [", ".join(found[i:i + 3]) for i in range(0, len(found), 3)]
    return MsgPage(lines[:5] or ["没发现设备"])


# ---------------- 任务槽：一任务一个文件（/task/t1.py … t10.py） ----------------
TASK_DIR = "/task"
TASK_MAX = 12
CUR_FILE = "/cur_task.txt"


def _makedirs(p):
    import os
    try:
        os.listdir(p)
        return
    except OSError:
        pass
    try:
        os.mkdir(p)
    except OSError:
        pass


def cur_task():
    try:
        f = open(CUR_FILE)
        s = f.read()
        f.close()                  # 必须显式关闭，否则写的内容可能没落盘
        return max(1, min(TASK_MAX, int(s.strip())))
    except Exception:
        return 1


def set_cur_task(n):
    try:
        f = open(CUR_FILE, "w")
        f.write(str(n))
        f.close()                  # 关键：不 close 的话内容留在缓存里，下次读到的还是旧值
    except Exception:
        pass


def task_path(n):
    return "%s/t%d.py" % (TASK_DIR, n)


def task_label(n):
    """读 /task/tN.py 头部的 TASK_LABEL = '备注'（积木里那个 4 字备注框）。

    只读前几行（用 readline，避免按字节截断把汉字切坏）。
    没有这一行或内容为空，返回空串 —— 菜单里就只显示图标、不显示文字。"""
    try:
        f = open(task_path(n))
    except Exception:
        return ""
    try:
        # 生成的程序里 TASK_LABEL 一般在前 30 行内，但前置 import/初始化可能更长，
        # 这里放宽到 80 行；读到 TASK_ID 之后再往后找也仍算有效。
        for _ in range(80):
            line = f.readline()
            if not line:
                break
            s = line.strip()
            if not s.startswith("TASK_LABEL"):
                continue
            v = s.split("=", 1)[1].strip() if "=" in s else ""
            if v[:1] in ("'", '"'):
                q = v[0]
                v = v[1:].split(q)[0]
            return v[:4]
        return ""
    except Exception:
        return ""
    finally:
        try:
            f.close()
        except Exception:
            pass


def task_exists(n):
    import os
    try:
        os.stat(task_path(n))
        return True
    except OSError:
        return False


def choose_task(n):
    set_cur_task(n)
    return "PARENT:0"        # 跳回上一页，并把光标停在“运行任务”(第1项)上，方便直接按确定


def clear_tasks():
    """清空主控里的全部任务程序（/task/tN.py），并把当前任务游标复位。

    系统设置 → 重置磁盘 → 清空任务；逐个文件删，删不掉的跳过，
    最后把 /cur_task.txt 也删了，下次进“选择任务”回到任务1。"""
    import os
    n = 0
    try:
        for name in os.listdir(TASK_DIR):
            if name.endswith(".py"):
                try:
                    os.remove(TASK_DIR + "/" + name)
                    n += 1
                except Exception:
                    pass
    except Exception:
        pass
    try:
        os.remove(CUR_FILE)
    except Exception:
        pass
    beep("done")
    return MsgPage(["任务已清空", "删除 %d 个程序" % n, "确定 返回"])


def reset_page():
    """系统设置 → 重置磁盘：先摆一句话，选“清空任务”才真删，防误触。"""
    return GridView([
        ("清空任务", icon_data, clear_tasks),
        ("取消", icon_info, None),
    ], "重置磁盘", "确认?")


def _abort_off():
    """关掉固件级中断开关、蜂鸣器静音，并把四个电机刹停（宁可停也不能乱跑）。"""
    beep_off()
    try:
        letu.abort(False)
    except Exception:
        pass
    for i in (1, 2, 3, 4):
        try:
            letu.motor(i, 0)          # 0 = 两路全高，刹车
        except Exception:
            pass


def run_task():
    """运行当前任务：黑屏 → 跑任务 → 结束/出错都回到程序应用菜单。

    任务运行期间由 C 侧监视 BOOT(GPIO0)，长按 600ms 抛 KeyboardInterrupt 落回菜单。
    不用 D46 是因为它同时是确定/返回键，长按判定会和菜单的长按返回打架。"""
    import sys
    n = cur_task()
    if not task_exists(n):
        return MsgPage(["任务%d 还没有程序" % n, "先用 蓝牙下载 传", "或电脑端串口上传"])
    oled.fill(0)
    oled.show()
    f = open(task_path(n))
    src = f.read()
    f.close()
    g = {"__name__": "__task__", "TASK_ID": n, "oled": oled, "i2c": i2c}
    # 蓝牙调试开着且电脑已连上时，任务里的 print 再发一份到 BLE：
    # 下载完程序不必插 USB 就能看见输出。比赛时开关是关的，这里连
    # import 都不会执行，零开销。
    # 只要蓝牙这条链路是连着的，任务里的 print 就发一份到 BLE：
    # 下载完程序不必插 USB 就能看见输出。以前这里还要求 /ble_dbg.txt 开关打开，
    # 而「蓝牙下载」页并不会写那个开关，从下载页连上的用户就永远收不到输出。
    try:
        import ble_repl
        if ble_repl.is_connected():
            ble_repl.attach_print_tee(g)
    except Exception:
        pass

    # 任务跑在子线程，主线程只等结束 —— 不能让任务里的大循环占住这个线程，
    # 否则 KeyboardInterrupt 抛出来也没人能接、菜单更回不去。
    # 中断由 C 侧那个监视 BOOT(GPIO0) 的任务触发，长按 600ms 抛 KeyboardInterrupt。
    if ABORT_OK:
        try:
            letu.abort(True)
        except Exception:
            pass
        st = {"done": False, "aborted": False}

        def _w():
            try:
                exec(src, g)
            except KeyboardInterrupt:
                st["aborted"] = True       # 长按 BOOT → 接住，落回菜单
            except Exception as e:
                sys.print_exception(e)
            finally:
                st["done"] = True

        import _thread
        try:
            _thread.stack_size(12 * 1024)
        except Exception:
            pass
        try:
            _thread.start_new_thread(_w, ())
        except Exception:
            # 起不了线程就退化为同步执行，宁可卡住也不能什么都不跑
            try:
                exec(src, g)
            except KeyboardInterrupt:
                st["aborted"] = True
            except Exception as e:
                sys.print_exception(e)
            st["done"] = True

        while not st["done"]:
            time.sleep_ms(20)
        try:
            letu.abort(False)              # 任务结束就关掉监视，之后长按 BOOT 只当"上"键
        except Exception:
            pass
        _abort_off()
        if st["aborted"]:
            beep("abort")                  # 被中断的提示音（三声低沉）
        if KEYS:
            KEYS.flush()
        return None

    # ---- 没有固件级中断能力的固件：同步执行，不提供按键打断 ----
    try:
        exec(src, g)
    except Exception as e:
        sys.print_exception(e)
    finally:
        _abort_off()
    if KEYS:
        KEYS.flush()
    return None              # None → 外层自动重画上一页（程序应用）


def _fs_kb():
    """返回 (总KB, 剩余KB)。statvfs = (bsize, frsize, blocks, bfree, bavail, ...)，
    块数以 frsize 为单位，所以用 frsize*blocks 才是字节总数。"""
    import os
    try:
        st = os.statvfs("/")
        return (st[1] * st[2]) // 1024, (st[1] * st[3]) // 1024
    except Exception:
        return 0, 0


def task_info():
    """任务信息：标题栏左侧=总容量、右侧=剩余；四宫格每格两行：任务N + 占用大小。"""
    import os
    tot, free = _fs_kb()
    items = []
    for i in range(1, TASK_MAX + 1):
        try:
            sz = os.stat(task_path(i))[6]
        except OSError:
            continue
        kb = (sz + 1023) // 1024
        items.append(("任务%d" % i, None, None, "%dK" % max(1, kb)))
    if not items:
        return MsgPage(["还没有任务程序", "用 蓝牙下载 传进来"])
    g = GridView(items, "总%dK" % tot, "剩%dK" % free)
    g.sel = cur_task() - 1
    if g.sel >= len(items):
        g.sel = 0
    return g


def _blog(msg):
    """把冷启动过程写进 /bootlog.txt（只追加，超过 4KB 就重来），断电重启后能查。"""
    try:
        try:
            if os.stat("/bootlog.txt")[6] > 4096:
                os.remove("/bootlog.txt")
        except OSError:
            pass
        with open("/bootlog.txt", "a") as f:
            f.write("%d %s\n" % (time.ticks_ms(), msg))
    except Exception:
        pass


def _bus_recover():
    """从设备（OLED/MPU）在冷上电时可能把 SDA 拉死，用 9 个 SCL 脉冲把它放出来，再补一个 STOP。"""
    scl = Pin(I2C_SCL, Pin.OPEN_DRAIN, value=1)
    sda = Pin(I2C_SDA, Pin.OPEN_DRAIN, value=1)
    time.sleep_us(50)
    for _ in range(9):
        scl.value(0)
        time.sleep_us(5)
        scl.value(1)
        time.sleep_us(5)
    sda.value(0)
    time.sleep_us(5)
    scl.value(1)
    time.sleep_us(5)
    sda.value(1)
    time.sleep_us(5)


PANEL_RETRY_MS = 1500        # 开机后这段时间内反复"补点亮"（实测面板 1.5 秒内就吃得住）
PANEL_RETRY_STEP = 100       # 补一次的间隔
# 只发"点亮类"命令：电荷泵 / 从 RAM 显示 / 正常极性 / 显示开 / 页寻址。
# 这些命令重复发送不会改变扫描结构，所以画面不闪；
# 千万不要在这里重发 0xD5/0xA8/0xD3/0x40/0xDA/0xC8/0xA1（会跳、会闪）。
_WAKE_SEQ = (0x8D, 0x14, 0xA4, 0xA6, 0x20, 0x02, 0xAF)
_PANEL_END = 0               # 重试窗口结束时刻（ticks）
_PANEL_NEXT = 0              # 下一次重试的时刻
_PANEL_ON = False            # 是否启用补点亮
_PANEL_N = 0                 # 已重试次数


def _panel_retry_tick():
    """开机后 PANEL_RETRY_MS 内周期性补发点亮命令 + 重绘当前帧。
    某次冷上电面板整块黑（总线通、写 RAM 通，就是不显像），实测跑起来以后
    重发点亮命令就能亮，不用按 RST。面板没有读回通道，所以按时间喂满窗口。"""
    global _PANEL_NEXT, _PANEL_N
    if not _PANEL_ON:
        return
    now = time.ticks_ms()
    if time.ticks_diff(_PANEL_END, now) <= 0:
        return
    if time.ticks_diff(_PANEL_NEXT, now) > 0:
        return
    _PANEL_NEXT = time.ticks_add(now, PANEL_RETRY_STEP)
    _PANEL_N += 1
    try:
        for _c in _WAKE_SEQ:
            oled._cmd(_c)
        oled.show()              # 只写数据，不动扫描结构，不闪
    except Exception:
        pass
    if time.ticks_diff(_PANEL_END, time.ticks_ms()) <= PANEL_RETRY_STEP:
        _blog("panel wake n=%d" % _PANEL_N)


def _boot_display():
    """冷上电：等电源稳定 -> 反复扫 0x3C（每 4 次做一次总线恢复并重建 I2C）。
    注意：这个 port 的 I2C 对象没有 deinit()，重建 = 直接再构造一个。
    返回 (i2c, attempt, cost_ms)"""
    t0 = time.ticks_ms()
    time.sleep_ms(120)                 # 面板上电稳定（软复位兜底，不用死等）
    i2c = None
    attempt = 0
    for attempt in range(1, 31):
        try:
            if i2c is None:
                i2c = I2C(0, scl=Pin(I2C_SCL), sda=Pin(I2C_SDA), freq=400000)
            if OLED_ADDR in i2c.scan():
                break
        except Exception:
            i2c = None
        if attempt % 4 == 0:           # 每 4 次：位操作把卡住的 SDA 放开，再重建总线
            try:
                _bus_recover()
            except Exception:
                pass
            i2c = None
        time.sleep_ms(50)
    cost = time.ticks_diff(time.ticks_ms(), t0)
    _blog("oled attempt=%d cost=%dms ok=%s" % (attempt, cost, i2c is not None))
    if i2c is None:
        # 实在扫不到也返回一个对象，后面画图不至于抛异常（屏幕本来就是黑）
        i2c = I2C(0, scl=Pin(I2C_SCL), sda=Pin(I2C_SDA), freq=400000)
    return i2c, attempt, cost


def make_home():
    """一级菜单：顶部标题栏 LetuRobot + 右侧蓝牙状态，下面四宫格（四项一屏，不翻页）。"""
    return GridView([
        ("程序应用", icon_play, None),
        ("内置测试", icon_test, None),
        ("修改数据", icon_data, None),
        ("系统设置", icon_sys, None),
    ], "LetuRobot", lambda: "BLE " + _ble_state())


def run():
    global oled, i2c, KEYS, _PANEL_END, _PANEL_NEXT, _PANEL_ON, _PANEL_N
    _PANEL_ON = False
    _PANEL_N = 0
    i2c, _att, _cost = _boot_display()
    oled = sh1106.SH1106(i2c, addr=OLED_ADDR, font=True, ctrl=OLED_CTRL)
    # 菜单里要显示学生自己起的 4 字任务名，cn_font 只有固定几十个字，
    # 所以把 12px 全量汉字库挂到菜单屏幕上（挂不上也不影响原有界面）。
    try:
        import hzkfont
        hzkfont.attach(oled)
    except Exception:
        pass
    # 冷上电时面板可能没吃到第一遍初始化命令，隔一下再补一遍（重复发无害）
    time.sleep_ms(30)
    try:
        _seq = sh1106._CMD_INIT_SH1106 if OLED_CTRL == "sh1106" else sh1106._CMD_INIT_SSD1306
        if OLED_CTRL == "sh1106":
            # 0xE2 = SH1106 软件复位：让面板状态机重跑一次内部 POR。
            oled._cmd(0xE2)
            time.sleep_ms(80)
        for _c in _seq:
            oled._cmd(_c)
        time.sleep_ms(20)
    except Exception:
        pass
    # 之后 1.5 秒内每 100ms 补一次"点亮"命令 + 重绘当前帧。
    # 只发 _WAKE_SEQ（不重发完整 init），所以画面不闪。
    try:
        _PANEL_ON = True
        _PANEL_END = time.ticks_add(time.ticks_ms(), PANEL_RETRY_MS)
        _PANEL_NEXT = time.ticks_add(time.ticks_ms(), PANEL_RETRY_STEP)
    except Exception:
        pass
    load_vol()                       # 恢复上次的音量档
    try:
        oled.contrast(_con_get())    # 恢复上次存的屏幕对比度
    except Exception:
        pass
    beep_off()
    beep("press")                    # 开机提示音：冷上电、软复位进来都响一声
    print("[menu] %s %s @%s 汉字源=%s 音量=%s oled尝试=%d/%dms" % (VER, OLED_CTRL, hex(OLED_ADDR),
                                                  "cn_font" if sh1106._CN else "HZK12", VOL_NAMES[VOL],
                                                  _att, _cost))
    k = Keys()
    KEYS = k

    def _task_choose_page():
        items = []
        for i in range(1, TASK_MAX + 1):
            if task_exists(i):
                # 图标固定是“方框里显示任务序号 N”；文字默认“任务N”，
                # 积木里填了 4 字备注就用备注顶替。
                lab = task_label(i)
                items.append((lab if lab else "任务%d" % i, icon_task_no(i),
                              (lambda n=i: choose_task(n))))
        if not items:
            return MsgPage(["还没有任务程序", "用 蓝牙下载 传进来"])
        return GridView(items, "选择任务", "当前%d" % cur_task())

    pages = {
        "prog": GridView([
            ("运行任务", icon_play, run_task),
            ("选择任务", icon_list, _task_choose_page),
            ("蓝牙下载", icon_ble, ble_download),
            ("蓝牙调试", icon_ble, ble_page),
        ], "程序应用", lambda: "BLE " + _ble_state(),
           lambda: str(cur_task())),
        "test": GridView([
            ("光电", icon_light, light_menu),
            ("陀螺仪", icon_info, gyro_yaw),
            ("编码器", icon_data, enc_test),
            ("马达", icon_play, motor_menu),
        ], "内置测试", lambda: "BLE " + _ble_state()),
        "data": GridView([
            ("陀螺仪", icon_info, gyro_page),
            ("循迹阈值", icon_data, None),
            ("起步速度", icon_data, spd_page),
        ], "修改数据", lambda: "BLE " + _ble_state()),
        "sys": GridView([
            ("系统信息", icon_info, sys_info),
            ("对比度", icon_test, contrast_page),
            ("重置磁盘", icon_data, reset_page),
            ("声音", icon_test, vol_page),
        ], "系统设置", lambda: "BLE " + _ble_state()),
    }

    def apply_sel(pg, tag):
        """把 "PARENT:3" 里的 3 落到本页光标上（越界自动夹住）。"""
        if ":" in tag:
            try:
                pg.sel = max(0, min(len(pg.items) - 1, int(tag.split(":")[1])))
            except Exception:
                pass

    _ble_tick_last = [0]

    def _ble_tick(pg):
        """空闲时定期刷右上角的 BLE 状态，并顺手补断开后欠的广播。

        ble_repl 断开后只是置了 _need_adv，真正 gap_advertise 得在中断之外做；
        菜单以前空闲什么都不干，于是断开就再也广播不出来、也重连不上。
        """
        try:
            import ble_repl
            ble_repl.pump()
        except Exception:
            pass
        now = time.ticks_ms()
        if time.ticks_diff(now, _ble_tick_last[0]) < 500:
            return
        _ble_tick_last[0] = now
        try:
            pg.draw_right(oled)
        except Exception:
            pass

    def interact(pg):
        """进入一个页面，长按 D46 返回上一层；返回值 None=正常返回，"PARENT:n"=要求上移一层并落光标。"""
        pg.draw(oled)
        while True:
            key = k.poll()
            if not key:
                _panel_retry_tick()
                _ble_tick(pg)
                time.sleep_ms(20)
                continue
            if key == "back":
                return None
            if key == "up":
                pg.move(-1)
                pg.draw(oled)
            elif key == "dn":
                pg.move(1)
                pg.draw(oled)
            elif key == "ok":
                cb = pg.items[pg.sel][-1]
                if not cb:
                    continue
                r = cb()
                if isinstance(r, str) and r.startswith("PARENT"):
                    return r                 # 冒泡给上一层，由它设光标
                if r is None:
                    pg.draw(oled)
                elif isinstance(r, MsgPage):
                    r.draw(oled)
                    while not k.poll():
                        time.sleep_ms(20)
                    pg.draw(oled)
                else:                        # 子页面（列表 / 四宫格）
                    back = interact(r)
                    if isinstance(back, str) and back.startswith("PARENT"):
                        apply_sel(pg, back)  # 光标落到本页对应项，留在本页等下一次按键
                    pg.draw(oled)

    def home():
        pg = make_home()
        pg.draw(oled)
        while True:
            key = k.poll()
            if not key:
                _panel_retry_tick()
                _ble_tick(pg)
                time.sleep_ms(20)
                continue
            if key == "up":
                pg.move(-1)
                pg.draw(oled)
            elif key == "dn":
                pg.move(1)
                pg.draw(oled)
            elif key == "ok":
                interact(pages[("prog", "test", "data", "sys")[pg.sel]])
                pg.draw(oled)

    # 刚上传完程序：进“程序应用”四宫格，光标直接停在第一格「运行任务」，
    # 按一下确定就跑，不用再去挑任务。不自动执行 —— 学生自己按更清楚。
    if BOOT_PAGE == "prog":
        try:
            pages["prog"].sel = 0
            interact(pages["prog"])
        except Exception:
            pass
    home()
