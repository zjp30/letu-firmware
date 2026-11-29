# -*- coding: utf-8 -*-
"""把预置的 vfs 镜像合进 MicroPython 的 firmware.bin。

为什么需要：
  manifest.py 里 main.py / boot.py 不能 freeze（MicroPython 只在文件系统里找这两个），
  而 write_flash 带 -e 会整片擦除，vfs 一空，冷启动就黑屏 —— 菜单根本不会被拉起来。
  所以把「已经格式化好、带着 main.py」的 vfs 镜像直接写进合并镜像的 0x2A0000。

用法：
  python tools/merge_vfs.py <firmware.bin> <vfs.img> <out.bin>
"""
import sys

APP_END = 0x2A0000          # factory 分区结束 / vfs 起始（partitions-letu-8MiB.csv）
VFS_SIZE = 0x100000         # vfs 分区大小 1MB
VFS_MAGIC = b'littlefs'     # 板子实际按 littlefs 挂载（分区表 subtype 写的是 fat，别被误导）


def main():
    fw_path, vfs_path, out_path = sys.argv[1], sys.argv[2], sys.argv[3]
    fw = open(fw_path, 'rb').read()
    vfs = open(vfs_path, 'rb').read()

    if len(fw) > APP_END:
        raise SystemExit('firmware.bin 有 %d 字节，超过 %#x，放不下 vfs' % (len(fw), APP_END))
    if len(vfs) != VFS_SIZE:
        raise SystemExit('vfs.img 必须正好 %d 字节，实际 %d' % (VFS_SIZE, len(vfs)))
    if VFS_MAGIC not in vfs[:64]:
        raise SystemExit('vfs.img 头部没有 littlefs 魔数，可能不是有效镜像')
    if fw[0] != 0xE9:
        raise SystemExit('firmware.bin 不是 ESP 镜像（首字节 %#x）' % fw[0])

    img = fw + b'\xff' * (APP_END - len(fw)) + vfs
    open(out_path, 'wb').write(img)
    print('merged %s + %s -> %s (%d bytes, 0x%x)' % (fw_path, vfs_path, out_path, len(img), len(img)))


if __name__ == '__main__':
    main()
