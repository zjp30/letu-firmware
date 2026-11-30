# hzkfont.py —— 12px 汉字点阵（Unicode 索引），给 OLED 的 ctext 兜底
#
# 为什么需要它：
#   sh1106.ctext 遇到汉字先查固件内置的 cn_font（只收了菜单用到的那几十个字），
#   查不到就画一个空心方框。学生随便写"你好"就是满屏方块。
#   font 分区里的 HZK12 又是按 GB2312 区位索引的，而 MicroPython 的 str 是 Unicode，
#   ord('你')=0x4F60 根本对不上 —— 所以那个类实际永远命中不了。
#
# 这个模块直接把字库文件按 Unicode 索引读进来，不依赖分区表、也不依赖编码转换。
#
# 用法（积木生成的代码里会自动插）：
#   import hzkfont
#   hzkfont.attach(oled)      # 之后 oled.ctext('你好', 0, 0) 就能出字

_PATH = '/hzk12u.bin'
_font = None


class Font:
    """字库文件：'HZ12' + N + 24 + 12 + 保留 + N*4 索引 + N*24 字形。"""

    def __init__(self, path=_PATH):
        self.ok = False
        self.size = 12
        self.gb = 24
        self.n = 0
        self.data_off = 0
        self.uni = b''
        self.idx = b''
        self.f = None
        try:
            f = open(path, 'rb')
            hdr = f.read(12)
            if len(hdr) < 12 or hdr[0:4] != b'HZ12':
                f.close()
                return
            self.n = hdr[4] | (hdr[5] << 8)
            self.gb = hdr[6] | (hdr[7] << 8)
            self.size = hdr[8] | (hdr[9] << 8)
            self.data_off = 12 + 4 * self.n
            tbl = f.read(4 * self.n)
            if len(tbl) < 4 * self.n:
                f.close()
                return
            uni = bytearray(self.n * 2)
            idx = bytearray(self.n * 2)
            for i in range(self.n):
                j = i * 4
                uni[i * 2] = tbl[j]
                uni[i * 2 + 1] = tbl[j + 1]
                idx[i * 2] = tbl[j + 2]
                idx[i * 2 + 1] = tbl[j + 3]
            self.uni = bytes(uni)
            self.idx = bytes(idx)
            self.f = f
            self.ok = self.n > 100
        except Exception:
            self.ok = False

    def _find(self, code):
        """二分查 unicode，返回字形序号；没有返回 -1。"""
        lo = 0
        hi = self.n - 1
        u = self.uni
        while lo <= hi:
            mid = (lo + hi) >> 1
            v = u[mid * 2] | (u[mid * 2 + 1] << 8)      # 索引表是小端
            if v == code:
                return mid
            if v < code:
                lo = mid + 1
            else:
                hi = mid - 1
        return -1

    def glyph(self, ch):
        if not self.ok:
            return None
        i = self._find(ord(ch))
        if i < 0:
            return None
        gi = self.idx[i * 2] | (self.idx[i * 2 + 1] << 8)
        off = self.data_off + gi * self.gb
        try:
            self.f.seek(off)
            return self.f.read(self.gb)
        except Exception:
            return None

    def count(self):
        return self.n


def font():
    global _font
    if _font is None:
        _font = Font()
    return _font


class _Bridge:
    """挂到 SH1106 实例上的替身：接口只需 glyph()/gb/size。"""

    def __init__(self, f):
        self.ok = f.ok
        self.gb = f.gb
        self.size = f.size
        self._f = f

    def glyph(self, ch):
        return self._f.glyph(ch)


def attach(scr):
    """让这块屏显示任意汉字。返回 True 表示字库可用。"""
    if scr is None:
        return False
    f = font()
    if not f.ok:
        return False
    scr.hzk = _Bridge(f)
    return True


def test(ch='你好'):
    """板子上自检：打印几个字的字模。"""
    f = font()
    print('hzkfont ok=%s 字数=%d' % (f.ok, f.n))
    for c in ch:
        g = f.glyph(c)
        print('--', c, 'None' if g is None else len(g))
        if g:
            for r in range(12):
                w = (g[r * 2] << 8) | g[r * 2 + 1]
                print(''.join('#' if (w >> (11 - x)) & 1 else '.' for x in range(12)))
