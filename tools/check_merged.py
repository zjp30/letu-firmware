# -*- coding: utf-8 -*-
"""烧录前自检：确认合并镜像里 bootloader / 分区表 / app / vfs 都在正确位置。

用法：python tools/check_merged.py <Letu_S3_lib.bin>
"""
import sys

APP_END = 0x2A0000
VFS_SIZE = 0x100000


def main():
    p = sys.argv[1]
    b = open(p, 'rb').read()
    problems = []

    if b[0] != 0xE9:
        problems.append('0x0 bootloader 头不对（%#x）' % b[0])
    if b[0x8000:0x8002] != b'\xaa\x50':
        problems.append('0x8000 分区表魔数不对（%s）' % b[0x8000:0x8002].hex())
    if b[0x10000] != 0xE9:
        problems.append('0x10000 app 头不对（%#x）' % b[0x10000])
    if b'littlefs' not in b[APP_END:APP_END + 64]:
        problems.append('0x%x 没有 littlefs 魔数，vfs 没合进去' % APP_END)
    if b'main.py' not in b[APP_END:APP_END + VFS_SIZE]:
        problems.append('vfs 里没有 main.py，刷完还是黑屏')

    if problems:
        for x in problems:
            print('  ✗ ' + x)
        raise SystemExit('自检未通过')

    print('自检通过：总长 %d 字节（%.2f MB），vfs@%#x 含 main.py'
          % (len(b), len(b) / 1048576.0, APP_END))


if __name__ == '__main__':
    main()
