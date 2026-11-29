# main.py —— 开机进菜单（刷机后传到板子根目录即可，不要冻结）
# menu.py 已经冻结进固件，这里只负责把它拉起来。
# 前面几行打点是为了定位"断电久置再上电偶发黑屏"：能看出是没进 Python、
# 还是进了 Python 但 menu 崩了。诊断完可以删掉，只剩 import menu / menu.run()。
import time


def _l(m):
    try:
        with open("/bootlog.txt", "a") as f:
            f.write("%d main.py %s\n" % (time.ticks_ms(), m))
    except Exception:
        pass


_l("entry")
try:
    import menu
    _l("menu imported")
    menu.run()
    _l("menu returned")
except Exception as e:
    _l("crash %r" % (e,))
