# -*- coding: utf-8 -*-
"""生成 12px 汉字点阵字库 hzk12u.bin（Unicode 索引版，给 /hzkfont.py 用）。

文件格式（小端）：
  0   .. 3   魔数 b'HZ12'
  4   .. 5   字数 N
  6   .. 7   每字字节数（24）
  8   .. 9   字号 px（12）
  10  .. 11  保留
  12  ..     索引区 N*4：[uni_hi, uni_lo, idx_hi, idx_lo]，按 unicode 升序
  data_off = 12 + 4N，第 idx 个字形 = data_off + idx*24

每个字形 12 行 × 2 字节，bit(11-列)=1 表示该像素点亮 —— 与 sh1106.ctext 一致。

为什么不用 GB2312 区位索引：MicroPython 的 str 是 Unicode，
板上拿不到 GB 码位（'你'.encode('gb2312') 实际返回 UTF-8），只能按 unicode 查。

用法：
  python tools/gen_hzk12.py                     # -> dist/hzk12u.bin
  python tools/gen_hzk12.py --probe 你好        # 顺便打印字模
"""
import os
import struct
import sys

from PIL import Image, ImageDraw, ImageFont

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
OUT = os.path.join(ROOT, 'dist', 'hzk12u.bin')

SIZE = 12
GLYPH = SIZE * 2
FONT_CANDIDATES = [
    r'C:\Windows\Fonts\simsun.ttc',
    r'C:\Windows\Fonts\simhei.ttf',
    r'C:\Windows\Fonts\msyh.ttc',
]


def load_font():
    for p in FONT_CANDIDATES:
        if os.path.exists(p):
            return ImageFont.truetype(p, SIZE), p
    raise SystemExit('找不到中文字体（simsun.ttc / simhei.ttf / msyh.ttc）')


def glyph_bytes(font, ch):
    img = Image.new('1', (SIZE, SIZE), 0)
    d = ImageDraw.Draw(img)
    d.text((0, -1), ch, font=font, fill=1)      # SimSun 12px 字面偏上，挪 1 像素居中
    out = bytearray()
    for r in range(SIZE):
        w = 0
        for c in range(SIZE):
            if img.getpixel((c, r)):
                w |= 1 << (SIZE - 1 - c)
        out.append((w >> 8) & 0xFF)
        out.append(w & 0xFF)
    return bytes(out)


def sample_chars():
    """GB2312 里能解码出来的汉字，按 unicode 去重。"""
    seen = {}
    for hi in range(0xB0, 0xF8):
        for lo in range(0xA1, 0xFF):
            try:
                ch = bytes((hi, lo)).decode('gb2312')
            except Exception:
                continue
            if len(ch) == 1 and ord(ch) > 0x7F:
                seen.setdefault(ord(ch), ch)
    return seen


def ascii_art(b):
    out = []
    for r in range(SIZE):
        w = (b[r * 2] << 8) | b[r * 2 + 1]
        out.append(''.join('#' if (w >> (SIZE - 1 - c)) & 1 else '.' for c in range(SIZE)))
    return '\n'.join(out)


def main():
    font, fp = load_font()
    print('字体:', fp)
    table = sample_chars()
    codes = sorted(table)
    print('汉字 %d 个（unicode 去重后）' % len(codes))

    glyphs = []
    blank = 0
    for code in codes:
        b = glyph_bytes(font, table[code])
        if not any(b):
            blank += 1
        glyphs.append(b)

    head = b'HZ12' + struct.pack('<HHHH', len(codes), GLYPH, SIZE, 0)
    index = bytearray()
    for i, code in enumerate(codes):
        index.extend(struct.pack('<HH', code, i))
    data = b''.join(glyphs)

    buf = head + bytes(index) + data
    os.makedirs(os.path.dirname(OUT), exist_ok=True)
    with open(OUT, 'wb') as fh:
        fh.write(buf)
    print('已生成 %s：%d 字节（索引 %d + 字形 %d，描不出来的 %d 个）'
          % (OUT, len(buf), len(index), len(data), blank))

    if '--probe' in sys.argv:
        i = sys.argv.index('--probe')
        if i + 1 < len(sys.argv):
            pos = {c: k for k, c in enumerate(codes)}
            for ch in sys.argv[i + 1]:
                code = ord(ch)
                if code not in pos:
                    print('\n--- %s 不在字库 ---' % ch)
                    continue
                k = pos[code]
                print('\n--- %s (U+%04X, 第 %d 个) ---' % (ch, code, k))
                print(ascii_art(glyphs[k]))


if __name__ == '__main__':
    main()
