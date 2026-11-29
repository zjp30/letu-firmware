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
HOLD_ABORT_MS = 450    # 任务运行中长按 D46 多久 → 复位回菜单

KEYS = None            # run() 里创建的按键实例，供 run_task() 清状态

# 固件级“长按中断”：新固件里 letu.abort(True) 会起一个 C 侧高优先级任务盯 D46，
# 长按约 450ms 调 mp_sched_keyboard_interrupt()，正在跑的任务会当场抛 KeyboardInterrupt。
try:
    import letu
except Exception:
    letu = None
ABORT_OK = (letu is not None) and hasattr(letu, "abort")

# ---------------- 蜂鸣器（GPIO45 无源蜂鸣器，靠 PWM 方波发声） ----------------
BEEP_PIN = 45
BEEP_ON = True         # 系统设置里可以关掉
_bz = None


def _bp(freq, ms):
    global _bz
    if _bz is None:
        _bz = machine.PWM(Pin(BEEP_PIN), freq=freq, duty_u16=0)
    _bz.freq(freq)
    _bz.duty_u16(32768)          # 50% 占空比方波，无源蜂鸣器最响
    time.sleep_ms(ms)
    _bz.duty_u16(0)


def beep(kind="press"):
    """press=单短声(2600Hz)  ok=两声上扬(2100/2700)  back=两声下沉(1500/1100)"""
    if not BEEP_ON:
        return
    try:
        if kind == "ok":
            _bp(2100, 40)
            time.sleep_ms(30)
            _bp(2700, 40)
        elif kind == "back":
            _bp(1500, 60)
            time.sleep_ms(65)
            _bp(1100, 60)
        else:
            _bp(2600, 30)
    except Exception:
        pass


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

# ---------------- 按键 ----------------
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
        pressed = self.ok.value() == 0
        if pressed and "ok" not in self._t:
            self._t["ok"] = now
        elif not pressed and "ok" in self._t:
            del self._t["ok"]
            if getattr(self, "_ok_block", False):
                self._ok_block = False
                return None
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

    def __init__(self, items, title=None, right=None):
        self.items = items
        self.title = title
        self.right = right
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
                rw = oled.cwidth(self.right, 12)
                oled.ctext(self.right, 121 - rw, 0, 1, 12)
            pgs = (n + self.PER - 1) // self.PER
            if pgs > 1:
                s = "%d/%d" % (page + 1, pgs)
                oled.text(s, 64 - 3 * len(s), 1, 1)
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
                # 两行文字模式（任务名 + 占用大小）
                w = oled.cwidth(name, 12)
                oled.ctext(name, x0 + (64 - w) // 2, y0 + 1, col, 12)
                if sub:
                    w2 = oled.cwidth(sub, 12)
                    oled.ctext(sub, x0 + (64 - w2) // 2, y0 + 14, col, 12)
            else:
                icon(oled, x0 + (64 - isz) // 2, y0, isz, col)
                w = oled.cwidth(name, 12)
                oled.ctext(name, x0 + (64 - w) // 2, y0 + isz, col, 12)
        oled.show()

    def move(self, d):
        n = len(self.items)
        if n:
            self.sel = (self.sel + d) % n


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
def _ble_state():
    try:
        import ble_repl
        return "ON" if getattr(ble_repl, "_adv_ok", False) else "OFF"
    except Exception:
        return "N/A"


def ble_download():
    """开启蓝牙下载模式：广播 + 服务。长按 D46 或 20 秒无人连自动退出。"""
    try:
        import ble_repl
    except Exception as e:
        return MsgPage(["没找到 ble_repl.py", "把脚本放进板子根目录", str(e)[:20]])
    p = MsgPage(["蓝牙下载模式", "等电脑连接 LETU-xxxx", "长按D46/20秒无连退出"])
    p.draw(oled)
    ok_pin = Pin(KEY_OK, Pin.IN, Pin.PULL_UP)
    try:
        ble_repl.run(idle_limit_ms=20000, key_pin=ok_pin)
    finally:
        try:
            ble_repl.stop()
        except Exception:
            pass
    return MsgPage(["蓝牙下载已关闭"])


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
                    "MPY %s" % sys.version.split()[1][:7],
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
TASK_MAX = 10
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


def task_exists(n):
    import os
    try:
        os.stat(task_path(n))
        return True
    except OSError:
        return False


def choose_task(n):
    set_cur_task(n)
    return "PARENT:1"        # 跳回上一页，并把光标停在“运行任务”(第2项)上，方便直接按确定


def _abort_off():
    """关掉固件级中断开关，并把四个电机刹停（宁可停也不能乱跑）。"""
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
    """运行当前任务：黑屏 → 跑任务 → 结束/出错/长按 D46 中断 都回到程序应用菜单。

    有固件级中断（letu.abort，C 侧 FreeRTOS 高优先级任务调 mp_sched_keyboard_interrupt）时，
    任务直接在本地线程跑，长按约 450ms 抛 KeyboardInterrupt，干净退出、不重启；
    老固件没有 letu.abort，就退回：任务子线程 + 主线程盯着 D46，长按复位兜底。"""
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

    if ABORT_OK:
        try:
            letu.abort(True)
        except Exception:
            pass
        try:
            exec(src, g)
        except KeyboardInterrupt:
            pass                       # 长按 D46 → 在这里接住，直接回菜单
        except Exception as e:
            sys.print_exception(e)
        finally:
            _abort_off()
        if KEYS:
            KEYS.flush()
        return None

    # ---- 没有固件级中断：子线程跑任务，主线程看 D46，长按复位兜底 ----
    import _thread
    st = {"done": False, "err": None}

    def worker():
        try:
            exec(src, g)
        except Exception as e:
            st["err"] = e
        st["done"] = True

    ok = Pin(KEY_OK, Pin.IN, Pin.PULL_UP)
    try:
        _thread.start_new_thread(worker, ())
    except Exception:
        try:
            exec(src, g)
        except Exception as e:
            sys.print_exception(e)
        if KEYS:
            KEYS.flush()
        return None

    held = None
    while not st["done"]:
        if ok.value() == 0:
            if held is None:
                held = time.ticks_ms()
            elif time.ticks_diff(time.ticks_ms(), held) > HOLD_ABORT_MS:
                if KEYS:
                    KEYS.flush()
                machine.reset()          # 长按 → 重启，任务立刻结束，回菜单
        else:
            held = None
        time.sleep_ms(20)
    if st["err"] is not None:
        sys.print_exception(st["err"])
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


def make_home():
    """一级菜单：顶部标题栏 LetuRobot + 右侧蓝牙状态，下面四宫格（四项一屏，不翻页）。"""
    return GridView([
        ("程序应用", icon_play, None),
        ("内置测试", icon_test, None),
        ("修改数据", icon_data, None),
        ("系统设置", icon_sys, None),
    ], "LetuRobot", "BT " + _ble_state())


def run():
    global oled, i2c, KEYS
    i2c = I2C(0, scl=Pin(I2C_SCL), sda=Pin(I2C_SDA), freq=400000)
    oled = sh1106.SH1106(i2c, addr=OLED_ADDR, font=True, ctrl=OLED_CTRL)
    print("[menu] %s @%s 汉字源=%s" % (OLED_CTRL, hex(OLED_ADDR), "cn_font" if sh1106._CN else "HZK12"))
    k = Keys()
    KEYS = k

    def _task_choose_page():
        items = []
        for i in range(1, TASK_MAX + 1):
            if task_exists(i):
                items.append(("任务%d" % i, icon_list, (lambda n=i: choose_task(n))))
        if not items:
            return MsgPage(["还没有任务程序", "用 蓝牙下载 传进来"])
        return GridView(items, "选择任务", "当前%d" % cur_task())

    pages = {
        "prog": GridView([
            ("选择任务", icon_list, _task_choose_page),
            ("运行任务", icon_play, run_task),
            ("蓝牙下载", icon_ble, ble_download),
            ("任务信息", icon_info, task_info),
        ], "程序应用"),
        "test": GridView([
            ("编码器", icon_data, None),
            ("陀螺仪", icon_info, gyro_test),
            ("光电", icon_light, None),
            ("马达", icon_play, None),
        ], "内置测试"),
        "data": GridView([
            ("速度Kp", icon_data, None),
            ("速度Ki", icon_data, None),
            ("循迹阈值", icon_data, None),
            ("陀螺零偏", icon_data, None),
        ], "修改数据"),
        "sys": GridView([
            ("系统信息", icon_info, sys_info),
            ("语言", icon_list, None),
            ("重置磁盘", icon_data, None),
            ("声音", icon_test, None),
        ], "系统设置"),
    }

    def apply_sel(pg, tag):
        """把 "PARENT:3" 里的 3 落到本页光标上（越界自动夹住）。"""
        if ":" in tag:
            try:
                pg.sel = max(0, min(len(pg.items) - 1, int(tag.split(":")[1])))
            except Exception:
                pass

    def interact(pg):
        """进入一个页面，长按 D46 返回上一层；返回值 None=正常返回，"PARENT:n"=要求上移一层并落光标。"""
        pg.draw(oled)
        while True:
            key = k.poll()
            if not key:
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

    home()
