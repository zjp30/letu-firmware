# boot.py —— MicroPython 启动后第一个执行的用户脚本。
#
# 做两件事：
#   1) 如果 /main.py 是 Mixly“上传”写进来的任务程序（文件里带 "# LETU-TASK-SLOT:N"），
#      就把它装成板载菜单的任务槽 /task/tN.py，再删掉 /main.py。
#      —— 这样上传完不会开机就闷头跑程序、也不会把菜单顶掉，而是在
#         程序应用 → 选择任务 → 任务N 里出现，选它才执行。
#   2) 拉起菜单（menu.py 已冻结进固件，menu.run() 是死循环，不会返回）。
import time
import os

MARK = "LETU-TASK-SLOT:"
TASK_MAX = 12


def _log(m):
    try:
        with open("/bootlog.txt", "a") as f:
            f.write("%d boot.py %s\n" % (time.ticks_ms(), m))
    except Exception:
        pass


def _install():
    """把 /main.py（Mixly 上传的程序）装进 /task/tN.py。返回一句给 bootlog 的说明。"""
    try:
        f = open("/main.py")
        src = f.read()
        f.close()
    except Exception:
        return "no main.py"

    n = 0
    for line in src.split("\n"):
        if line.startswith("# " + MARK):
            try:
                n = int(line.split(":", 1)[1].strip())
            except Exception:
                n = 0
            break
    if n < 1 or n > TASK_MAX:
        return "main.py 不是任务程序"

    p = "/task/t%d.py" % n
    try:
        try:
            os.mkdir("/task")
        except Exception:
            pass
        f = open(p, "w")
        f.write(src)
        f.close()                      # 必须关，否则内容还留在缓存里
        f = open(p)
        back = f.read()
        f.close()
        if back != src:                # 按内容回读比对（按字符数比会因中文多字节误判）
            return "写 %s 校验失败" % p
        os.remove("/main.py")
        return "装成 %s" % p
    except Exception as e:
        return "安装失败 %r" % (e,)


try:
    _log(_install())
except Exception as e:
    _log("install crash %r" % (e,))

try:
    import menu
    menu.run()
except Exception as e:
    _log("menu crash %r" % (e,))
