# -*- coding: utf-8 -*-
"""离线更新预置 vfs 镜像（board/LETU_S3/vfs.img）里的文件。

为什么离线改：板子上直接改要占串口，改完还得 read_flash 抓回来。
littlefs-python 能直接在镜像里读写，结果和板子上挂载的是同一个文件系统。

用法：
  python tools/update_vfs.py board/LETU_S3/vfs.img board/LETU_S3 boot.py main.py
"""
import sys

from littlefs import LittleFS

BLOCK = 4096
COUNT = 256          # 4096 * 256 = 1MB


def main():
    img, src_dir, *names = sys.argv[1:]
    raw = bytearray(open(img, 'rb').read())
    assert len(raw) == BLOCK * COUNT, 'vfs.img 必须正好 1MB'

    fs = LittleFS(block_size=BLOCK, block_count=COUNT, mount=False)
    fs.context.buffer = raw
    fs.mount()

    for name in names:
        data = open('%s/%s' % (src_dir, name), 'rb').read()
        with fs.open('/' + name, 'wb') as f:
            f.write(data)
        print('写入 /%s  %d B' % (name, len(data)))

    # 清掉调试产物，保持镜像干净（板子第一次启动会自己重建 bootlog.txt）
    try:
        fs.remove('/bootlog.txt')
        print('删除 /bootlog.txt')
    except Exception:
        pass

    print('镜像内文件:', fs.listdir('/'))
    fs.unmount()
    open(img, 'wb').write(bytes(fs.context.buffer))
    print('已写回 %s（%d B）' % (img, len(fs.context.buffer)))


if __name__ == '__main__':
    main()
