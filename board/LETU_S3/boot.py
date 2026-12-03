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

# 蓝牙上传（米思齐直连）是直接往 /task/tN.py 写的，父目录不存在就 ENOENT，
# 于是出现"传完没反应、槽位里也没有"。全新板子的 vfs 里没有 /task，
# 而 _install() 只有 USB 上传才会走到，所以这里开机就先把它建好。
try:
    os.stat("/task")
except OSError:
    try:
        os.mkdir("/task")
    except Exception:
        pass


def _log(m):
    try:
        with open("/bootlog.txt", "a") as f:
            f.write("%d boot.py %s\n" % (time.ticks_ms(), m))
    except Exception:
        pass


def _install():
    """把 /main.py（Mixly 上传的程序）装进 /task/tN.py。

    返回 (是否装成功, 任务号, 说明)。用元组而不是中文串判断，
    免得 startswith("装成") 这种比较在编码/截断时莫名失败。
    """
    try:
        f = open("/main.py")
        src = f.read()
        f.close()
    except Exception:
        return (False, 0, "no main.py")

    n = 0
    for line in src.split("\n"):
        if line.startswith("# " + MARK):
            try:
                n = int(line.split(":", 1)[1].strip())
            except Exception:
                n = 0
            break
    if n < 1 or n > TASK_MAX:
        return (False, 0, "main.py 不是任务程序")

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
            return (False, 0, "校验失败")
        os.remove("/main.py")
        # 刚传进来的这个槽位立刻成为"当前任务"：
        # 不写这一笔，上传到任务5之后光标虽停在「运行任务」，
        # run_task() 读到的还是上一次的 cur_task，一按确定就跑错槽位。
        try:
            f = open("/cur_task.txt", "w")
            f.write(str(n))
            f.close()
        except Exception:
            pass
        return (True, n, "ok")
    except Exception as e:
        return (False, 0, "安装失败 %r" % (e,))


installed = False
_task_n = 0
try:
    installed, _task_n, _msg = _install()
    _log(_msg if installed else ("no task: " + _msg))
    if installed:
        try:
            import menu
            menu.BOOT_PAGE = "prog"        # 停在四宫格，光标在第一格「运行任务」
            _log("BOOT-PROG-SET")
        except Exception as e:
            _log("BOOT-PROG-FAIL %r" % (e,))
except Exception as e:
    _log("install crash %r" % (e,))

# /fw_new 是烧固件时随 vfs 一起写进来的标记：第一次上电响三声并删掉，
# 之后就当普通开机，不再响。
fw_new = False
try:
    os.stat("/fw_new")
    fw_new = True
except OSError:
    fw_new = False

try:
    import menu
    if fw_new or installed:
        try:
            menu.load_vol()
            menu.beep("done")          # 三声上扬：上传/刷机成功
        except Exception:
            pass
        if fw_new:
            try:
                os.remove("/fw_new")
            except Exception:
                pass
            _log("fw_new beep done")
    # 上传完直接跑的标记已经在上面 _install 之后设好（BOOT_PAGE/BOOT_TASK）。
    # 蓝牙一律不在开机时启动：只有菜单「系统设置 → 蓝牙调试 → 打开」才广播。
    # 以前这里会按 /ble_next.txt 或上次的开关自动恢复，导致没点也能被电脑搜到。
    #
    # 唯一例外：刚用米思齐通过蓝牙传完程序、板子 soft reboot 的那一次。
    # 这时 ble_repl 留了 /ble_next.txt，把服务开起来让米思齐重连就能看到输出；
    # 标记用完即删，之后冷启动（比赛）永远不会自动广播。
    _resume = False
    try:
        os.stat("/ble_next.txt")
        _resume = True
        os.remove("/ble_next.txt")
    except OSError:
        pass
    if _resume or installed:
        try:
            import ble_repl
            ble_repl.start_service()
            ble_repl.install_print_tee()
            _log("ble resume on")
        except Exception as e:
            _log("ble resume fail %r" % (e,))
    menu.run()
except Exception as e:
    _log("menu crash %r" % (e,))
