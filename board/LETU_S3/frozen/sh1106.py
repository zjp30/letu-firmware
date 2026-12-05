# sh1106.py —— 128x64 单色 OLED 驱动（软 I2C，SDA=GPIO8 / SCL=GPIO9）
#              兼容 SH1106（1.3 寸最常见）和 SSD1306（少数 1.3 寸 / 0.96 寸）
#
# 只依赖 framebuf：ASCII 用固件自带 8x8 字库，中文用 font 分区里的 HZK12 点阵。
#
# 用法：
#   from machine import I2C, Pin
#   i2c = I2C(0, scl=Pin(9), sda=Pin(8), freq=400000)
#   oled = sh1106.SH1106(i2c)                     # 默认 SH1106 @0x3C（1.3 寸）
#   oled = sh1106.SH1106(i2c, ctrl="ssd1306")     # 若是 SSD1306 就改这个
#   oled = sh1106.SH1106(i2c, addr=0x3D)          # 地址不对时
#   oled.fill(0); oled.text("Hello", 0, 0); oled.ctext("程序应用", 0, 16); oled.show()
#
import framebuf

# 内置汉字表（cn_font.py）。放不进板子或没传这个文件时自动退回 HZK12。
try:
    import cn_font as _CN
except Exception:
    _CN = None

# SH1106：RAM 132 列，屏从第 2 列开始 → col_offset=2
_CMD_INIT_SH1106 = (
    0xAE,           # display off
    0xD5, 0x80,     # clock div
    0xA8, 0x3F,     # multiplex 64
    0xD3, 0x00,     # display offset 0
    0x40,           # start line 0
    0x8D, 0x14,     # charge pump on
    0x20, 0x02,     # memory mode: page
    0xA1,           # segment remap
    0xC8,           # COM scan direction remap
    0xDA, 0x12,     # COM pins
    0x81, 0xCF,     # contrast
    0xD9, 0xF1,     # pre-charge
    0xDB, 0x40,     # VCOMH
    0xA4, 0xA6,     # display from RAM / normal
    0xAF,           # display on
)

# SSD1306：RAM 正好 128 列 → col_offset=0
# 0xAD 0x30 是 1.3 寸内建 DC-DC 必须的开关，0.96 寸上加了也无害
_CMD_INIT_SSD1306 = (
    0xAE,
    0xD5, 0x80,
    0xA8, 0x3F,
    0xD3, 0x00,
    0x40,
    0x8D, 0x14,
    0xAD, 0x30,     # internal DC-DC on（1.3 寸必备）
    0x20, 0x02,
    0xA1,
    0xC8,
    0xDA, 0x12,
    0x81, 0x7F,     # 1.3 寸电流偏大，对比度别拉满
    0xD9, 0x22,
    0xDB, 0x35,
    0xA4, 0xA6,
    0xAF,
)


class HZK12:
    """从 MicroPython 的 font 分区读 12x12 汉字点阵。

    每个字 24 字节：12 行 × 2 字节（每行取高 12 位）。
    偏移 = base + ((GB2312 区码-0xB0) * 94 + (位码-0xA1)) * 24
    如果字库不是这个排布，把 base / glyph_bytes 调一下即可，或 close=False 只用 ASCII。
    """

    def __init__(self, label="font", base=4, glyph_bytes=24, size=0):
        self.ok = False
        self.part = None
        self.base = base
        self.gb = glyph_bytes
        self.size = size
        self._blk = bytearray(512)     # 分区只能按 512 字节块读，做一次缓存
        self._blk_no = -1
        try:
            import esp32
            sub = getattr(esp32.Partition, "SUBTYPE_ANY", 0xFF)   # v1.27 没这个名字，用 0xFF
            res = esp32.Partition.find(esp32.Partition.TYPE_DATA, sub, label=label)
            self.part = res[0] if isinstance(res, (list, tuple)) else res
            if self.part:
                self.size = self.part.info()[3]
                self.ok = self.size > 1000
                if not self.ok:
                    print("[font] 分区 %s 只有 %d 字节" % (label, self.size))
        except Exception as e:
            print("[font] 没有 %s 分区（用内置 cn_font 就够）: %s" % (label, e))

    def read(self, off, n):
        """从 font 分区读任意字节：底层只有 readblocks(块号, 512B缓冲)。"""
        out = bytearray()
        while n > 0:
            b = off >> 9
            o = off & 0x1FF
            if self._blk_no != b:
                self._blk_no = -1
                self.part.readblocks(b, self._blk)
                self._blk_no = b
            take = min(n, 512 - o)
            out.extend(self._blk[o:o + take])
            off += take
            n -= take
        return bytes(out)

    def _index(self, ch):
        code = ord(ch)
        if code < 0x80:
            return -1
        hi = code >> 8
        lo = code & 0xFF
        if hi < 0xB0:
            return -1
        return self.base + ((hi - 0xB0) * 94 + (lo - 0xA1)) * self.gb

    def glyph(self, ch):
        i = self._index(ch)
        if not self.ok or i < 0 or i + self.gb > self.size:
            return None
        return self.read(i, self.gb)

    def probe(self, ch="程"):
        g = self.glyph(ch)
        if not g:
            print("[font] 没有 '%s' 的点阵（ok=%s size=%s）" % (ch, self.ok, self.size))
            return
        print("[font] '%s' 前 24 字节: %s" % (ch, " ".join("%02X" % b for b in g)))
        for r in range(12):
            w = (g[r * 2] << 8) | g[r * 2 + 1]
            line = ""
            for c in range(12):
                line += "#" if (w >> (15 - c)) & 1 else "."
            print("   " + line)


class SH1106(framebuf.FrameBuffer):
    def __init__(self, i2c, addr=0x3C, w=128, h=64, font=False, ctrl="sh1106"):
        self.i2c = i2c
        self.addr = addr
        self.w = w
        self.h = h
        self.ctrl = ctrl
        self.col_offset = 2 if ctrl == "sh1106" else 0
        self.pages = h // 8
        self.buf = bytearray(self.pages * w)
        super().__init__(self.buf, w, h, framebuf.MONO_VLSB)
        self.hzk = HZK12() if font else None
        init = _CMD_INIT_SH1106 if ctrl == "sh1106" else _CMD_INIT_SSD1306
        for c in init:
            self._cmd(c)
        self.fill(0)
        self.show()

    # ---------- 底层 ----------
    def _cmd(self, *cmds):
        for c in cmds:
            self.i2c.writeto(self.addr, bytes((0x00, c)))

    def _data(self, data):
        self.i2c.writeto(self.addr, b"\x40" + data)

    def show_pages(self, p0, p1):
        """只刷 p0~p1 这几页（每页 8 行高），文字单行刷新用它，比整屏快 4 倍。"""
        lo = 0x00 | (self.col_offset & 0x0F)
        hi = 0x10 | (self.col_offset >> 4)
        if p0 < 0:
            p0 = 0
        if p1 > self.pages - 1:
            p1 = self.pages - 1
        for page in range(p0, p1 + 1):
            self._cmd(0xB0 | page, lo, hi)
            self._data(self.buf[page * self.w:(page + 1) * self.w])

    def show(self):
        # SH1106 的 RAM 是 132 列（屏从第 2 列开始）；SSD1306 就是 128 列
        self.show_pages(0, self.pages - 1)

    def contrast(self, v):
        self._cmd(0x81, v & 0xFF)

    def invert(self, on):
        self._cmd(0xA7 if on else 0xA6)

    def power(self, on):
        self._cmd(0xAF if on else 0xAE)

    # ---------- 中文 ----------
    # 点阵格式：size×size，size 行 × 2 字节，bit(size-1) = 最左像素
    #   cn_font 12px → 24 字节/字（高 12 位有效）
    #   cn_font 16px → 32 字节/字（16 位全用）
    def cwidth(self, s, size=12):
        n = 0
        for ch in s:
            n += 6 if ord(ch) < 0x80 else size
        return n

    def ctext(self, s, x, y, color=1, size=12):
        """混排串（ASCII 用固件 8x8 字库，汉字优先用内置 cn_font，退回 HZK12）。返回结束 x。"""
        cx = x
        for ch in s:
            if ord(ch) < 0x80:
                self.text(ch, cx, y + (2 if size == 12 else 4), color)
                cx += 6
                continue
            g = None
            if _CN:
                g = _CN.get(ch, size)
            if g is None and self.hzk:
                g = self.hzk.glyph(ch)
                if g and len(g) != size * 2:      # HZK12 只当 12px 用
                    g = None
            if g:
                for r in range(size):
                    w = (g[r * 2] << 8) | g[r * 2 + 1]
                    for c in range(size):
                        if (w >> (size - 1 - c)) & 1:
                            px, py = cx + c, y + r
                            if 0 <= px < self.w and 0 <= py < self.h:
                                self.pixel(px, py, color)
            else:
                # 没有字库就画个空心框，至少能看出“这里有个汉字”
                self.rect(cx, y, size - 1, size - 1, color)
            cx += size
        return cx

    def ctext_c(self, s, y, color=1, size=12):
        """整行居中。"""
        return self.ctext(s, max(0, (self.w - self.cwidth(s, size)) // 2), y, color, size)
