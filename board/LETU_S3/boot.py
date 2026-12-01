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


installed = False
try:
    msg = _install()
    installed = msg.startswith("装成")
    _log(msg)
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
    if installed:
        menu.BOOT_PAGE = "prog"        # 上传完程序直接停到“程序应用”二级页
        _log("open prog page")
    # 要不要开蓝牙广播：/ble_next.txt（下载完的一次性标记，用完即删）
    # 或「系统设置 → 蓝牙调试」的常开开关。两者都没有就完全不碰蓝牙，
    # 比赛就是这么跑的。
    _want_ble = False
    try:
        os.stat("/ble_next.txt")
        _want_ble = True
        try:
            os.remove("/ble_next.txt")
        except Exception:
            pass
        _log("ble_next once")
    except Exception:
        pass
    if not _want_ble:
        _dbg_fn = getattr(menu, "ble_dbg_on", None)
        if _dbg_fn is not None:
            try:
                _want_ble = _dbg_fn()
            except Exception:
                _want_ble = False
    if _want_ble:
        try:
            import ble_repl
            ble_repl._debug = False
            # 起后台 REPL 服务线程：只 start() 的话板子只广播+镜像 print，
            # 米思齐发进来的命令没人读、没人应答，表现就是“连上但收不到数据”。
            ble_repl.start_service()
            try:
                ble_repl.install_print_tee()   # print 同时进蓝牙串口 serial_BT
            except Exception:
                pass
            _log("ble dbg on")
        except Exception as e:
            _log("ble dbg fail %r" % (e,))
    menu.run()
except Exception as e:
    _log("menu crash %r" % (e,))
