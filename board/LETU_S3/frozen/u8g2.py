# u8g2.py —— 米思齐 Python 积木用的“u8g2 替身”
#
# Arduino 版积木用的是 U8G2_SH1106_128X64_NONAME_F_HW_I2C，
# 这里用 sh1106.py（同一块屏，SH1106 128x64 @0x3C，SDA=8/SCL=9）+ cn_font 12px 汉字实现，
# 只复刻积木真正用到的那部分 API，函数名、参数顺序、y 坐标语义都跟 u8g2 保持一致：
#
#   oled = u8g2.U8G2()          # 等价 U8G2_SH1106_128X64_NONAME_F_HW_I2C u8g2(...)
#   oled.begin()                # 等价 u8g2.begin()
#   oled.enableUTF8Print()      # 空操作（本身就是 UTF8）
#   oled.firstPage()            # 清缓冲，开始一页
#   oled.nextPage()             # 送屏，返回 False（单页缓冲，和 C++ 版循环一致）
#   oled.clearDisplay()         # 清缓冲
#   oled.drawUTF8(x, y, s)      # y 是基线，和 u8g2 一样
#   oled.setCursor(x, y); oled.print(s)   # y 是基线
#   oled.drawBox(x, y, w, h) / oled.setDrawColor(c)
#
# 汉字来自冻结的 cn_font（12px），ASCII 走固件 8x8 字库，混排宽度自动算。
import machine
import sh1106

I2C_SDA = 8
I2C_SCL = 9
OLED_ADDR = 0x3C


class U8G2:
    W = 128
    H = 64

    def __init__(self, addr=OLED_ADDR, size=12):
        self.addr = addr
        self.size = size
        self.color = 1
        self.pos_top = False
        self.cx = 0
        self.cy = 0
        self.ok = False
        self.oled = None

    # ---------- 初始化 ----------
    def begin(self):
        if self.oled is not None:
            return self.ok
        try:
            i2c = machine.I2C(0, scl=machine.Pin(I2C_SCL), sda=machine.Pin(I2C_SDA), freq=400000)
        except Exception:
            # 端口上 I2C(0) 可以被重复构造（menu.py 也是这么干的），
            # 真失败就当作总线被占，后面尝试复用 encoder 里的那份
            i2c = None
            try:
                import encoder
                i2c = encoder.InitI2C()
            except Exception:
                i2c = None
        if i2c is None:
            print("[u8g2] I2C 初始化失败，屏幕不可用")
            return False
        try:
            self.oled = sh1106.SH1106(i2c, addr=self.addr, w=self.W, h=self.H, font=False)
            self.ok = True
        except Exception as e:
            print("[u8g2] 屏幕初始化失败:", e)
            self.ok = False
        return self.ok

    def enableUTF8Print(self):
        return None

    def setFont(self, *args):
        return None

    def setFontPosTop(self):
        # 打开后 y 变成“文字顶边”，和 u8g2 的 setFontPosTop 一致
        self.pos_top = True

    def setFontPosBaseline(self):
        self.pos_top = False

    def getDisplayWidth(self):
        return self.W

    def getDisplayHeight(self):
        return self.H

    def setI2CAddress(self, v):
        # 0x78 = 0x3C << 1，这里只留个记录
        if v >= 0x80:
            v = v >> 1
        self.addr = v

    # ---------- 画布 ----------
    def _buf(self):
        if self.oled is None:
            self.begin()
        return self.oled

    def setDrawColor(self, c):
        self.color = 1 if c else 0

    def clearBuffer(self):
        o = self._buf()
        if o:
            o.fill(0)

    def clearDisplay(self):
        self.clearBuffer()

    def firstPage(self):
        self.clearBuffer()

    def nextPage(self):
        o = self._buf()
        if o:
            try:
                o.show()
            except Exception:
                pass
        return False

    def drawBox(self, x, y, w, h):
        o = self._buf()
        if o:
            o.fill_rect(int(x), int(y), int(w), int(h), self.color)

    def drawFrame(self, x, y, w, h):
        o = self._buf()
        if o:
            o.rect(int(x), int(y), int(w), int(h), self.color)

    def _text(self, s, x, y):
        o = self._buf()
        if not o:
            return int(x)
        s = str(s)
        top = int(y) if self.pos_top else int(y) - self.size + 2
        return o.ctext(s, int(x), top, self.color, self.size)

    def drawUTF8(self, x, y, s):
        self._text(s, x, y)

    def drawString(self, x, y, s):
        self._text(s, x, y)

    def setCursor(self, x, y):
        self.cx = int(x)
        self.cy = int(y)

    def print(self, *vals):
        s = ""
        for v in vals:
            s += str(v)
        end = self._text(s, self.cx, self.cy)
        self.cx = end

    def println(self, *vals):
        self.print(*vals)
        self.cx = 0
        self.cy += self.size + 2
