# ble_repl.py —— BLE 上的"串口 REPL"（不依赖 os.dupterm）
#
# 背景：这块固件（ESP32-S3 / MicroPython v1.27.0）的 os.dupterm 不接受 Python
#       自定义流对象（报 stream operation not supported），所以本脚本自己在板端
#       实现 MicroPython 的 raw REPL 字节协议，让网页/米思齐把 BLE 当串口用：
#
#       收到 0x01(Ctrl-A) → 进 raw 模式，回 "raw REPL; CTRL-B to exit\r\n>"
#       收到 0x04(Ctrl-D) → 执行当前累积的命令，按 raw 格式回：
#                           <stdout> \x04 <stderr> \x04 > 
#       收到 0x02(Ctrl-B) → 回普通模式
#       收到 0x03(Ctrl-C) → 清掉当前命令
#
# 用法：
#   import ble_repl
#   ble_repl.run()        # 广播 + 阻塞服务（上传窗口期用它；按 RST 退出）
#   ble_repl.start()      # 只广播，不服务（仅为了能被搜到）
#   ble_repl.diag()       # 体检
#
# 注意：上传完成后米思齐会 machine.reset()，板子重启，正常跑 main.py。

import bluetooth
import sys
import io
import os
import time
import micropython
from micropython import const

_IRQ_CENTRAL_CONNECT = const(1)
_IRQ_CENTRAL_DISCONNECT = const(2)
_IRQ_GATTS_WRITE = const(3)
_IRQ_MTU_EXCHANGED = const(21)
_IRQ_CONN_UPDATE = const(27)

_FLAG_WRITE_NO_RESPONSE = const(0x0004)
_FLAG_WRITE = const(0x0008)
_FLAG_NOTIFY = const(0x0010)

_NUS_SVC = "6e400001-b5a3-f393-e0a9-e50e24dcca9e"
_NUS_TX = "6e400003-b5a3-f393-e0a9-e50e24dcca9e"    # 板子 → 网页
_NUS_RX = "6e400002-b5a3-f393-e0a9-e50e24dcca9e"    # 网页 → 板子

_BANNER = b"\r\nMicroPython v1.27.0 on 2026-11-28; LetuRobot ESP32-S3 with ESP32S3\r\n"
_RAW_PROMPT = b"raw REPL; CTRL-B to exit\r\n>"

_ble = None
_conn = None
_mtu = 20
_tx_handle = None
_rx_handle = None
_rxbuf = bytearray()
_name = ""
_adv_ok = False
_serving = False
_disc_ms = 0           # 收到 DISCONNECT 的时刻；宽限期内重连就当没断
_ever_rx = False       # 本次服务期间是否真收到过电脑写入
_debug = False
_try_ts = 0         # 关掉逐包日志：每收一包都往 USB 打印会拖慢蓝牙上传
_VER = "ble_repl v4（v4 = 长按 D46 可退出下载模式）"   # 打印在终端，方便确认板子里跑的是哪一版

_BTLOG = "/btlog.txt"


def _btlog(msg):
    """诊断日志开关。默认关掉：每写一条都要动 flash，上传时来回写会明显拖慢。
    要排故障时把下面 return 那行注释掉，就会记到 /btlog.txt。"""
    # return  # 临时打开排障
    try:
        import os
        with open(_BTLOG, "a") as f:
            f.write(str(msg) + "\n")
        if os.stat(_BTLOG)[6] > 3000:
            # 只留最后一段，不要整个删：整份删会把 start/adv/mtu 这些
            # 前面的关键记录一起清掉，出问题时正好看不到原因。
            txt = open(_BTLOG).read()
            with open(_BTLOG, "w") as f:
                f.write(txt[-1200:])
    except Exception:
        pass


def _u(s):
    return bluetooth.UUID(s)


def _adv_payload(name):
    payload = bytearray()
    payload += b"\x02\x01\x06"
    nb = name.encode()
    payload += bytes((len(nb) + 1, 0x09)) + nb
    return payload


def _resp_payload():
    u = bytes.fromhex(_NUS_SVC.replace("-", ""))
    return bytes((len(u) + 1, 0x07)) + u


def _adv_name():
    # 广播名带 MAC 后两字节，和 1201c 一致：LETU-639E，多块板同场也能分清。
    # 这块固件的 config("mac") 返回 (addr_type, b"\xb0\xa6...")，要取第二个。
    try:
        r = _ble.config("mac")
    except Exception:
        try:
            _b = bluetooth.BLE()
            _b.active(True)
            time.sleep_ms(300)
            r = _b.config("mac")
        except Exception:
            return "LETU-0000"
    try:
        if isinstance(r, tuple):
            r = r[1]
        return "LETU-%02X%02X" % (r[4], r[5])
    except Exception:
        return "LETU-0000"


def _start_adv(retry=True):
    global _adv_ok, _name
    _name = _adv_name()
    adv = _adv_payload(_name)
    try:
        _ble.gap_advertise(None)
    except Exception:
        pass
    try:
        _ble.gap_advertise(200000, adv_data=adv, resp_data=_resp_payload(), connectable=True)
        _adv_ok = True
        _btlog("adv(resp) OK " + _name)
        return True
    except Exception:
        pass
    try:
        _ble.gap_advertise(200000, adv_data=adv, connectable=True)
        _adv_ok = True
        _btlog("adv(plain) OK " + _name)
        return True
    except Exception as e:
        # pump() 是从菜单主循环每帧调进来的，这里绝不能长时间重试：
        # 3 × (150+100)ms = 750ms，主线程就卡在蜂鸣器和屏幕刷新上。
        # 只有启动流程（retry=True）才值得等，主循环里让下一帧再说。
        if not retry:
            _btlog("adv FAIL(no-retry) %r" % (e,))
            _adv_ok = False
            return False
        # 这条 -30 基本是上一次广播没彻底停掉导致的状态冲突，隔一会再试几次
        for _k in range(3):
            try:
                time.sleep_ms(150)
                _ble.gap_advertise(None)
                time.sleep_ms(100)
                _ble.gap_advertise(200000, adv_data=adv, connectable=True)
                _adv_ok = True
                _btlog("adv retry OK %d" % _k)
                return True
            except Exception:
                pass
        print("广播失败:", e)
        _btlog("adv FAIL %r" % (e,))
        _adv_ok = False
        return False


def _send(data):
    """发到中心设备。

    关键：这块 NimBLE 固件在 peripheral 角色下经常不上报 CONNECT(1)，
    而米思齐/网页连上后是**先等 ">>>" 再发东西**，在它发第一包之前
    没有任何 write 事件，_conn 一直是 None —— 于是欢迎语发不出去，
    对方等不到 ">>>" 又不发命令，双方互等到超时，表现就是
    “连着但一个字都收不到”。这里在 _conn 为空时按单连接默认句柄 1
    试发一次，发成功就说明链路真的在，立刻把 _conn 记住。
    """
    global _conn, _adv_ok, _adv_ts, _try_ts
    if _tx_handle is None or _ble is None:
        _btlog("tx skip handle=%s ble=%s" % (_tx_handle, _ble is not None))
        if _debug:
            print("[tx] 跳过：tx=%s" % (_tx_handle,))
        return 0
    # 没连上时按句柄 1 试发是必要的（米思齐连上后先等 ">>>" 才发东西，
    # 不试发就永远拿不到 _conn）。但每条 print 都试一次、失败还重试 3 次
    # 各 sleep 40ms，等于每次 print 白等 120ms —— USB 打印比蓝牙还慢就是这么来的。
    # 所以试发按 1 秒节流：首包照发，其余间隔内直接跳过。
    if _conn is None:
        _now = time.ticks_ms()
        if time.ticks_diff(_now, _try_ts) < 1000:
            return 0          # 一个字节都没发，调用方要留着数据
        _try_ts = _now
    # 句柄不能写死成 1。这块 NimBLE 在 peripheral 下分配的单连接句柄实测是
    # 0/1/2 都可能，而 CONNECT 事件又经常漏报，_conn 就一直空着。拿错句柄
    # gatts_notify 必然抛异常，于是每包都 tx giveup，数据在 _tx_pend 里打转，
    # 表现就是"上传完、连着、但串口一个字都没有"。
    if _conn is not None:
        cands = (_conn, _conn, _conn)    # 已拿到句柄：同句柄重试 3 次，扛 ENOMEM
    else:
        cands = (1, 0, 2)                # 还不知道句柄：扫一遍，通了立刻记住
    n = _mtu
    for i in range(0, len(data), n):
        part = data[i:i + n]
        ok = False
        for _h in cands:
            try:
                _ble.gatts_notify(_h, _tx_handle, part)
                ok = True
                if _conn is None:
                    _conn = _h
                    _btlog("tx first OK h=%d mtu=%d" % (_h, n))
                break
            except Exception as e:
                # OSError(12)=ENOMEM：协议栈的发送缓冲被写满了。
                # 一个 50KB 脚本按 244 字节连续 notify 两百多包，中间不让一下
                # 必然满；以前一报错就 break，长输出只能发出去开头一点点，
                # 表现就是"连上了但串口里几乎没东西"。
                if _conn is not None:
                    _btlog("tx busy @%d h%d %r" % (i, _h, e))
                    time.sleep_ms(40)
        if not ok:
            _btlog("tx giveup @%d total=%d" % (i, len(data)))
            # 任务在跑，菜单不刷新，没人调 pump；而且 _conn 早就是 None，
            # 断开中断第一句就 return，_need_adv 根本没被设上。所以这里不看
            # 任何标志，直接按节流强制重开广播，否则永远是“不广播也不连接”。
            try:
                if not _adv_ok and time.ticks_diff(time.ticks_ms(), _adv_ts) > 1500:
                    _adv_ts = time.ticks_ms()
                    _start_adv()
            except Exception:
                pass
            # 返回已经发出去的字节数（就是这个 i），不是笼统的 False。
            # 以前一律返回 False，_flush_tx 就把整批从第一个字节重新塞回缓冲，
            # 下一轮又从头再发一遍前几包 —— 蓝牙串口里看到的就是同一段数据
            # 反复出现，像是程序在死循环里一直打印。
            return i
        # 只有一次要发多包时才让步。上传脚本时板子每收一块只回 3 个字节，
        # 单包也硬等 6ms 的话，两千多块累计就是十几秒 —— 这就是
        # "加了限流之后上传反而变慢" 的原因。
        if len(data) > n:
            time.sleep_ms(6)
    if _debug:
        print("[tx] 通知 %d 字节 mtu=%d" % (len(data), n))
    return len(data)


_RESUME_FILE = "/ble_next.txt"

_TX_GAP_MS = 30
_tx_last = 0
_tx_pend = bytearray()
_flush_n = 0       # 只给自己看：前几次 flush 写进 btlog，确认输出真的发出去了


def make_tee_print():
    """做一个 print：USB 和蓝牙双写。

    不能靠替换 builtins.print —— 菜单、boot、各驱动模块来回 import，
    builtins 里那份随时可能被换掉或压根没换成功（实测 _tee_installed=False
    时程序跑得欢，蓝牙一个字都没有）。用户程序的 globals 里直接塞这一份，
    走 sys.stdout 写 USB、走 send_text 写蓝牙，绕开所有中间人。
    """

    def _p(*args, **kwargs):
        try:
            sep = kwargs.get("sep", None)
            end = kwargs.get("end", None)
            s = (" " if sep is None else sep).join([str(a) for a in args])
            s += "\n" if end is None else end
        except Exception:
            return
        try:
            import sys
            sys.stdout.write(s)
        except Exception:
            pass
        try:
            send_text(s)
        except Exception:
            pass

    return _p


def _flush_tx():
    """把攒着的输出一次性发出去。"""
    global _tx_last, _tx_pend
    if not _tx_pend or _tx_handle is None:
        return
    buf = bytes(_tx_pend)
    _tx_pend = bytearray()
    _tx_last = time.ticks_ms()
    try:
        global _flush_n
        if _flush_n < 3:
            _flush_n += 1
            _btlog("flush#%d %dB conn=%s" % (_flush_n, len(buf), _conn))
    except Exception:
        pass
    sent = _send(buf)
    if not isinstance(sent, int):
        sent = 0
    if sent < len(buf):
        # 只把没发出去的那一截放回缓冲。以前是不管发到哪一律整批回填，
        # 于是已经成功的前几包下一轮又从头重发，蓝牙侧看到同一批数据反复出现。
        _tx_pend.extend(buf[sent:])


def send_text(s):
    """把一段文本发到已连接的 BLE 中心设备。

    30ms 内的输出先攒着、由 run() 的循环统一补发。用户程序里
    "延时5ms + 打印角度"这种，一秒两百次 print，每次都单发一包 notify
    会直接把协议栈发送缓冲写满（OSError 12），后面的全丢掉。
    攒成整批发，既省包又不会堵死。
    """
    global _tx_last, _tx_pend
    if _tx_handle is None:
        return
    try:
        if not isinstance(s, str):
            s = str(s)
    except Exception:
        return
    if not s:
        return
    _tx_pend.extend(s.encode("utf-8", "ignore"))
    if len(_tx_pend) > 1500:
        _tx_pend = _tx_pend[-1500:]
    if time.ticks_diff(time.ticks_ms(), _tx_last) < _TX_GAP_MS:
        return
    _flush_tx()


def attach_print_tee(g):
    """给 exec 用的 globals 装一个 print：同时走 USB 和 BLE。"""
    try:
        import builtins
        real = builtins.print
    except Exception:
        real = print

    def _p(*args, **kwargs):
        try:
            real(*args, **kwargs)
        except Exception:
            pass
        try:
            sep = kwargs.get("sep", None)
            end = kwargs.get("end", None)
            s = (" " if sep is None else sep).join([str(a) for a in args])
            s += "\n" if end is None else end
            send_text(s)
        except Exception:
            pass

    g["print"] = _p


_tee_installed = False


def install_print_tee():
    """把内建 print 换成 USB + BLE 双写，重复调用安全。

    这样菜单、任务脚本、驱动模块里的 print 都能出现在蓝牙串口里，
    不只是在 run_task 里注入的那一份。
    """
    global _tee_installed, _debug
    if _tee_installed:
        return True
    try:
        import builtins
    except Exception:
        return False
    orig = getattr(builtins, "print", None)
    if orig is None:
        return False

    def _tee(*args, **kwargs):
        global _debug          # 没有这句，下面 _debug = False 会把它变成局部变量，
                               # 第一次读取就 NameError —— print 一调用就炸
        try:
            orig(*args, **kwargs)
        except Exception:
            pass
        # 关掉本模块的调试打印，避免 _send 里再 print 造成递归
        keep = _debug
        _debug = False
        try:
            sep = kwargs.get("sep", None)
            end = kwargs.get("end", None)
            s = (" " if sep is None else sep).join([str(a) for a in args])
            s += "\n" if end is None else end
            send_text(s)
        except Exception:
            pass
        finally:
            _debug = keep

    try:
        builtins.print = _tee
        _tee_installed = True
        return True
    except Exception:
        return False


_evs = []          # 最近收到的 BLE 事件，diag() 里打印，用来确认 CONNECT/WRITE 有没有来
_need_adv = False  # 断开后待补广播：NimBLE 不允许在 IRQ 里 gap_advertise
_adv_ts = 0        # 断开时刻，用来等协议栈把链路资源放开
_ADV_DELAY_MS = 2000


def pump():
    """在中断之外补广播。断开时把 _need_adv 置位，由主循环或状态查询补上。

    以前是在 _IRQ_CENTRAL_DISCONNECT 里直接 _start_adv()，被 try 吞掉异常，
    表现就是断开后不再广播、扫不到设备、标题栏永远 OFF，重连也连不回来。

    有两点必须躲开：
    1. gap_advertise 在 IRQ 上下文里调不动，得挪到主循环；
    2. 断开瞬间重开广播，NimBLE 会返回成功但实际没发出去（扫描扫不到），
       所以断开后先等 _ADV_DELAY_MS 让链路资源释放再重开。

    加了 _bye 判据：用户点过「断开」以后，菜单每帧都会调 pump() 刷标题栏，
    要是不挡住，广播会被它一帧一帧地重新开回来 —— 界面明明退出了，
    手机还能搜到 LETU-xxxx。_bye 只在下次进蓝牙下载页（start_service）时清。
    """
    global _need_adv, _adv_ok, _adv_ts
    if _bye:
        return
    if not _need_adv:
        return
    if _conn is not None:
        # 已经连着就别动广播：gap_advertise(None) 会把现有链路踢断
        _need_adv = False
        return
    if _ble is None:
        _need_adv = False
        return
    if time.ticks_diff(time.ticks_ms(), _adv_ts) < _ADV_DELAY_MS:
        return
    try:
        _ble.gap_advertise(None)
    except Exception:
        pass
    ok = False
    try:
        ok = _start_adv(retry=False)
    except Exception:
        ok = False
    if ok:
        _need_adv = False
    else:
        # 没成再等一轮，别把标志清掉导致再也不试
        _adv_ts = time.ticks_ms()


def _adv_now(_arg=None):
    """在主上下文重开广播（由 micropython.schedule 从断开中断里调度进来）。

    断开后 controller 要几百毫秒才把链路资源放开，这段时间里
    gap_advertise 会返回成功但实际一个包都不发 —— 表现就是扫描扫不到、
    连不回去。所以这里既等待又重试。
    """
    global _need_adv
    for _i in range(15):
        time.sleep_ms(60)
        if _ble is None:
            _need_adv = False
            return
        try:
            _ble.gap_advertise(None)
        except Exception:
            pass
        try:
            if _start_adv():
                _need_adv = False
                return
        except Exception:
            pass


def _irq(event, data):
    global _conn, _mtu, _rxbuf, _need_adv, _adv_ts, _serving, _disc_ms, _ever_rx, _adv_ok
    global _svc_on
    try:
        if len(_evs) < 40:
            _evs.append((event, data[0] if data else -1))
    except Exception:
        pass
    if event == _IRQ_CENTRAL_CONNECT:
        _conn = data[0]
        _disc_ms = 0
        _rxbuf = bytearray()
        print("BLE 已连接 conn=%s" % (data[0],))
    elif event == _IRQ_CENTRAL_DISCONNECT:
        # 协议栈刚 active(True) 时会抛一次杂散的断开事件，那时本来就没连过；
        # 把它当成"电脑断开"就会刚点开一秒就退出、根本来不及配对。
        if _conn is None:
            return
        _conn = None
        # 电脑那边一断开就收摊，但只认"真的用过"的连接：
        # Windows 蓝牙后台会不停把已配对的 LETU 连上又放掉（没发过一个字节），
        # 那属于探测，不能算用户断开 —— 否则刚点开下载页一秒就弹回菜单。
        if not _ever_rx:
            _need_adv = True
            print("BLE 探测连接断开，继续等待")
            return
        _disc_ms = time.ticks_ms()
        # 断开后广播就真的没了，必须把状态标成未广播，否则 start() 看到
        # _adv_ok 还是 True 会直接早退，以为还在广播 —— 实际一个包都不发。
        _adv_ok = False
        _adv_ts = time.ticks_ms()
        # 必须重新开广播：上传完米思齐会关掉 GATT，如果这里不补广播，
        # 板子既不广播也连不上，网页那边却还显示"已连接"，点串口当然没反应。
        _need_adv = True
        print("BLE 已断开，重新广播")
    elif event == _IRQ_MTU_EXCHANGED:
        # 这块固件在 peripheral 角色下不上报 _IRQ_CENTRAL_CONNECT(1)，
        # 只有 MTU(21)/断开(2)/连接参数更新(27)。_conn 以前只靠 CONNECT 赋值，
        # 于是永远是 None，send_text 第一句就 return —— 电脑端一个字都收不到。
        # 这三个事件都带 conn_handle，就地补上。
        _conn = data[0]
        _disc_ms = 0
        try:
            v = data[1] - 3
            _mtu = 20 if v < 20 else (v if v < 509 else 509)
            _btlog("mtu=%d raw=%d" % (_mtu, data[1]))
        except Exception:
            _mtu = 20
        if _debug:
            print("[mtu] 协商后 = %d conn=%s" % (_mtu, _conn))
    elif event == _IRQ_CONN_UPDATE:
        try:
            _conn = data[0]
            _disc_ms = 0
        except Exception:
            pass
    elif event == _IRQ_GATTS_WRITE:
        # 能收到写入就说明这条连接是活的，顺便把 conn 记住（有时 CONNECT 事件会错过）
        _conn = data[0]
        _disc_ms = 0
        _ever_rx = True
        chunk = None
        try:
            chunk = _ble.gatts_read(data[1])
        except Exception as e:
            if _debug:
                print("[rx] gatts_read 失败 handle=%s: %r" % (data[1], e))
            return
        if chunk:
            if len(_rxbuf) + len(chunk) > 4096:
                # bytearray 不支持切片删除，溢出就整块丢掉重来
                _rxbuf = bytearray()
            _rxbuf.extend(chunk)
            # 用户点「断开」的暗号：在这条写入中断里就地认，不等服务线程。
            # 见 _bye_hit() 的说明 —— run() 卡住时缓冲没人读，页面就退不出去。
            if b"#LETU-BYEBYE" in chunk:
                _bye_hit()
            if _debug:
                print("[rx irq] handle=%s %dB" % (data[1], len(chunk)))
        elif _debug:
            print("[rx irq] handle=%s 空（可能是别的特征值）" % (data[1],))


def start(name_prefix=None):
    """只做初始化和广播，不阻塞。"""
    global _ble, _tx_handle, _rx_handle
    # 必须连 _tx_handle 一起判：_bye_hit() 收到「断开」暗号时会把句柄清成 None
    # （否则用户程序的 print 会一直卡在 gatts_notify 重试上），可 _adv_ok 不一定
    # 已经落下。只看 _adv_ok 就早退，服务根本没重新注册，句柄永远是 None ——
    # 表现就是退回蓝牙页以后一个字都收不到。
    if _ble is not None and _adv_ok and _tx_handle is not None:
        return True
    if _ble is None:
        # 第一次上电：建协议栈，必须等够 2 秒广播才真的出包
        try:
            _ble = bluetooth.BLE()
            _ble.active(True)
            try:
                _ble.config(mtu=247)
            except Exception:
                pass
        except Exception as e:
            print("蓝牙初始化失败:", e)
            _ble = None
            return False
        time.sleep_ms(2000)
    else:
        # 已经建过协议栈（stop 只停广播、不关栈），这里只把它重新拉起来。
        # 以前 stop 里 active(False) 再 active(True)，第二次经常失败 ——
        # 表现就是"断开后再点蓝牙下载，电脑搜不到设备"。
        try:
            if not _ble.active():
                _ble.active(True)
                time.sleep_ms(600)
        except Exception:
            pass
    try:
        _ble.irq(_irq)
        # MicroPython 文档明确要求：注册服务前必须先停掉广播
        try:
            _ble.gap_advertise(None)
        except Exception:
            pass
        time.sleep_ms(150)
        svc = (_u(_NUS_SVC), (
            (_u(_NUS_TX), _FLAG_NOTIFY,),
            (_u(_NUS_RX), _FLAG_WRITE | _FLAG_WRITE_NO_RESPONSE,),
        ))
        res = _ble.gatts_register_services((svc,))
        _tx_handle, _rx_handle = res[0][0], res[0][1]
    except Exception as e:
        print("GATT 注册失败:", e)
        return False
    ok = _start_adv()
    if _debug:
        print("BLE 设备名:", _name, "| 广播:", ok, "| 句柄 tx=%s rx=%s" % (_tx_handle, _rx_handle))
    return ok


_svc_on = False
_bye = False        # 收到用户点「断开」的暗号：由写入中断直接置位，不等服务线程


def _bye_hit():
    """在中断里就地认暗号，不等 run() 线程来读缓冲。

    以前 #LETU-BYEBYE 只是攒进 _rxbuf，靠 run() 的轮询循环搬出来才判。
    可 run() 做长跑打印时会卡在 gatts_notify 的重试里不出来，暗号躺在缓冲里
    永远没人看，_svc_on 就一直是 True —— 页面一直挂在「蓝牙下载」退不出去。

    暗号是 GATT 写进来的，写入中断必然先看到它，所以在这里当场把 _svc_on
    落下，页面下一轮 60ms 就能退出，与 run() 是否卡死无关。

    关键是顺手把 _tx_handle 清掉：用户程序还在后台跑、还在 print，只要句柄
    还在，每次 print 都会走 _flush_tx -> _send -> gatts_notify。对端已经走了，
    每个数据包要试 3 个句柄、每个失败后 sleep 40ms，一次就是 120ms 的阻塞，
    主线程被反复拖住 —— 表现就是蜂鸣器变卡、按键和「运行任务」像死了一样。
    清成 None 之后 send_text 第一行就 return，一个字节都不会再碰协议栈。

    这里只做纯 Python 赋值，不调任何 bluetooth API：中断上下文里 gap_* 调不动，
    而且从别的线程去碰协议栈正是刚才那次卡死的原因。
    """
    global _bye, _serving, _svc_on, _tx_handle, _tx_pend, _rxbuf, _adv_ok, _need_adv
    _bye = True
    _serving = False
    _svc_on = False
    _tx_handle = None
    _tx_pend = bytearray()
    _rxbuf = bytearray()
    # 句柄清了，广播状态就不能还留着 True：start() 早退要看 _adv_ok，
    # 不清它就等于告诉下一次"服务好着呢"，结果重进蓝牙页不重注册服务，
    # 句柄一直是 None，蓝牙一个字都不出。
    _adv_ok = False
    # 断开中断随后会把 _need_adv 置 True（那一刻 _conn 还在），留着它
    # 菜单的 pump() 下一帧就去补广播了。pump() 里另有 _bye 闸，这里再清一遍
    # 是为了不依赖调用顺序。
    _need_adv = False


def start_service(idle_limit_ms=0):
    """在后台线程里起 REPL 服务，让米思齐发进来的命令真的被执行。

    以前菜单「蓝牙调试→打开」和 boot.py 开机分支只调 start()：
    只广播 + 把 print 镜像出去，没人读 _rxbuf、没人应答 Ctrl-A。
    米思齐连上后先在串口上找 ">>>"，板子一声不吭，于是表现为
    “连着但一个字节都收不到”。这里补上真正的服务线程。
    """
    global _svc_on, _serving, _bye
    if _svc_on:
        return True
    _bye = False        # 上一次会话的"断开"标记不能带进来，否则刚进页面就退
    if not start():
        return False
    # _serving 和 _svc_on 都要在起线程之前置好：线程一跑起来就检查 _serving，
    # 晚一步置位它直接退出，页面看到 _svc_on 变 False 就会"进去秒退"。
    _serving = True
    _svc_on = True

    def _worker():
        global _svc_on
        try:
            run(idle_limit_ms=idle_limit_ms, _already_started=True)
        except Exception as e:
            try:
                print("[svc] 退出 %r" % (e,))
                sys.print_exception(e)
            except Exception:
                pass
        finally:
            _svc_on = False
            _serving = False
            # 线程结束（电脑点断开 / 长按退出）就把广播收掉。
            # 只停广播、不关协议栈，下次点蓝牙下载几十毫秒就能重开。
            try:
                stop()
            except Exception:
                pass

    try:
        import _thread
        try:
            _thread.stack_size(14 * 1024)
        except Exception:
            pass
        _thread.start_new_thread(_worker, ())
        return True
    except Exception as e:
        print("后台服务线程起不来:", e)
        _svc_on = False
        _serving = False
        return False


def stop():
    global _ble, _conn, _adv_ok, _serving, _disc_ms, _ever_rx
    global _svc_on, _tx_handle, _rx_handle, _mtu, _need_adv, _bye
    _serving = False
    _disc_ms = 0
    _ever_rx = False
    _need_adv_off = True
    # 这几项必须一起清：只清 _ble 不清 _svc_on，下次 start_service() 会
    # 立刻 return True 假成功 —— 页面显示“已开启”但一点广播都不发，
    # 表现就是“串口又没数据”。句柄不清，重新注册服务后也可能用旧句柄发。
    _svc_on = False
    _tx_handle = None
    _rx_handle = None
    _mtu = 20
    b = _ble
    _t0 = time.ticks_ms()
    try:
        if b:
            # 只在"确实还在广播"时才停：_bye_hit() 里已经把 _adv_ok 置 False，
            # 走正常断开路径时这里基本是空转。gap_advertise 每次都是同步的
            # 协议栈调用、BLE 线程一直持着 GIL，主线程（蜂鸣器/按键/屏幕）只能干等。
            if _adv_ok:
                try:
                    b.gap_advertise(None)
                except Exception:
                    pass
            # 电脑侧点了「断开」，但 NimBLE 有时还认为连着。这时 active(False)
            # 会报 "connection(s) still up" 直接失败，广播就停不下来。
            # 先主动把这条连接踢掉，再关协议栈。
            try:
                c = _conn
                if c is not None:
                    b.gap_disconnect(c)
            except Exception:
                pass
            # 不再 active(False)：关栈之后重新开，在这块固件上第二次经常
            # 起不来（搜不到设备 / 连上没服务）。停广播 + 踢掉连接已经
            # 满足"关闭"语义——扫不到、也连不上，但栈还在，下次秒开。
            if _adv_ok:
                # NimBLE 有时第一次 gap_advertise(None) 返回成功但实际还在发包，
                # 所以要补刀；但补的次数越少越好，每次都是持 GIL 的同步调用。
                time.sleep_ms(20)
                for _i in range(2):
                    try:
                        b.gap_advertise(None)
                    except Exception:
                        pass
                    time.sleep_ms(10)
    finally:
        # 只在真的拖了时间时吱一声，正常断开（广播已停）应该几乎不打印。
        try:
            _dt = time.ticks_diff(time.ticks_ms(), _t0)
            if _dt > 30:
                print("[stop] 收摊用了 %dms" % _dt)
        except Exception:
            pass
        # 不清 _ble：协议栈留着待命，下次 start() 只需重新注册服务 + 广播，
        # 几十毫秒就绪。关掉再建一次的话，第二次经常起不来看起来就是"连不上"。
        _conn = None
        _adv_ok = False
        # _need_adv 必须在这里清掉：上面 gap_disconnect 会触发一次断开中断，
        # 那一刻 _conn 还是老的，中断里会把 _need_adv 置 True。留着它，菜单
        # 主循环的 pump() 下一帧就把广播又开回来了 —— 用户点了「断开」，
        # 界面退了，可手机/电脑还能搜到 LETU-xxxx，等于没关。
        _need_adv = False


def ensure_tx():
    """确保发送句柄在。句柄丢了（服务被重建/重启过）时重新注册一次服务。

    任务跑起来如果 _tx_handle 是 None，send_text 会一路静默丢弃，
    表现就是 USB 有输出、蓝牙一个字没有。
    """
    global _tx_handle, _rx_handle
    if _tx_handle is not None and _ble is not None:
        return True
    # 用户点过「断开」就别再自己拉起来。run_task() 一进来就调本函数，
    # 不加这道闸，断开后点「运行任务」会把服务和广播又注册一遍，句柄回到有值，
    # 用户程序的 print 重新走 gatts_notify —— 对端早走了，每个包重试 3 次、
    # 每次 sleep 40ms，蜂鸣器和按键全被拖住，看着就是"卡死"。
    if _bye:
        return False
    # 判据用 _ble 而不是 _svc_on：
    # _ble 为空 = 这次上电从没开过蓝牙，绝不能在这里把协议栈拉起来，否则
    #   没点「蓝牙下载」也会冒出一台 LETU-xxxx。冷启动必定走这里。
    # _ble 非空 = 用户这次上电确实开过蓝牙。服务线程可能已经收掉了
    #   （上传完米思齐会断开重连，那条路径会把 _serving/_svc_on 清零并停广播），
    #   这时必须恢复，否则跑任务时 print 全被静默丢掉。
    # _svc_on 是易变的瞬时状态，拿它当判据会导致"上传完就跑任务 -> 没数据"。
    if _ble is None:
        return False
    _btlog("ensure_tx: handle=%s ble=%s -> 重新 start()" % (_tx_handle, _ble is not None))
    try:
        start()
    except Exception as e:
        _btlog("ensure_tx start fail %r" % (e,))
        return False
    return _tx_handle is not None


def is_connected():
    # 菜单标题栏每次刷屏都会问一次，正好顺手把断开后欠的广播补上
    pump()
    return _conn is not None


# ---------------- raw REPL 服务 ----------------
def _run_bg_code(code, name="<ble-run>"):
    """后台线程跑一段用户程序（含死循环也不会卡住 BLE 服务线程）。"""
    g = {"__name__": "__main__"}
    try:
        g["print"] = make_tee_print()
    except Exception:
        pass

    def _w():
        try:
            exec(compile(code, name, "exec"), g)
        except Exception as e:
            try:
                sys.print_exception(e)
            except Exception:
                pass

    try:
        import _thread
        try:
            _thread.stack_size(12 * 1024)
        except Exception:
            pass
        _thread.start_new_thread(_w, ())
        return True
    except Exception:
        return False


def _exec(cmd_bytes):
    """执行一段代码，返回 (stdout_bytes, stderr_bytes)

    MicroPython 的 sys 没有 stdout/stderr，所以用「临时顶替 globals 里的 print」
    来抓输出；异常用 sys.print_exception(e, 流) 抓。
    """
    out = io.StringIO()
    err = io.StringIO()
    g = globals()
    write_out = out.write

    def _cap_print(*args, **kwargs):
        sep = kwargs.get("sep", " ")
        end = kwargs.get("end", "\n")
        buf = []
        for a in args:
            buf.append(str(a))
        write_out(sep.join(buf) + end)

    g["print"] = _cap_print
    try:
        code = cmd_bytes.decode("utf-8")
        # 整段用户程序（带死循环/长循环）不能在服务线程里同步跑：
        # 一卡住就再也回不了包，米思齐那边看着"已连接"却永远没数据。
        # 这种丢后台线程，立刻回一个空结果，连接继续保持。
        if ("while True" in code or "while 1" in code) and ("print(" in code or "letu" in code):
            if _run_bg_code(code):
                return b"", b""
        exec(compile(code, "<ble>", "exec"), g)
    except Exception as e:
        try:
            sys.print_exception(e, err)
        except Exception:
            err.write(repr(e))
    finally:
        try:
            del g["print"]
        except Exception:
            pass
    return out.getvalue().encode("utf-8", "ignore"), err.getvalue().encode("utf-8", "ignore")


_main_bg_on = False
_upload_done = False   # 上传完（Ctrl-D 收到且 main.py 跑起来）给下载页一个"可以退了"的信号


def _pick_program():
    """找出刚上传进来的用户程序。

    米思齐（Mixly 4.0）上传时写的是 /task/tN.py，不是 /main.py —— 只认
    /main.py 的话，上传明明成功了，程序却根本没跑，串口自然一个字都没有。
    所以先看 /main.py，没有再取 /task 里修改时间最新的 .py。
    """
    try:
        return open("/main.py").read(), "/main.py"
    except Exception:
        pass
    best = None
    best_t = -1
    try:
        import os
        for n in os.listdir("/task"):
            if not n.endswith(".py"):
                continue
            p = "/task/" + n
            try:
                t = os.stat(p)[8]
            except Exception:
                t = 0
            if t >= best_t:
                best_t = t
                best = p
    except Exception:
        return None, None
    if best is None:
        return None, None
    try:
        return open(best).read(), best
    except Exception:
        return None, None


def _start_main_bg():
    """上传完成后**不自动跑程序**，只做两件事：

    1. 如果米思齐写的是 /main.py，把它搬进任务槽 /task/tN.py，
       这样菜单「程序应用 → 任务N」里能选到刚传的这版；
    2. 置 _upload_done，让下载页退回四宫格。

    程序什么时候跑由用户决定 —— 点「运行任务」才跑。任务运行里
    menu.run_task() 会调 attach_print_tee，蓝牙连着就照样有输出。
    之前是上传完直接在后台线程开跑，用户没点运行就看到电机转，
    不符合预期。
    """
    global _upload_done
    try:
        import boot
        msg = boot._install()
        _btlog("install: %s" % msg)
    except Exception as e:
        _btlog("install fail %r" % (e,))
    try:
        src, path = _pick_program()
        _btlog("upload done, program=%s" % path)
    except Exception:
        pass
    _upload_done = True
    return True


def run(idle_limit_ms=0, key_pin=None, key_long_ms=800, on_link=None, _already_started=False):
    """阻塞服务：把 BLE 当串口 REPL。

    idle_limit_ms : 超过这么久没有连接/收发就自动退出（0 = 不退出）
    key_pin       : 给一个 Pin，长按 key_long_ms 也能退出（菜单里当“关闭”键用）
    on_link       : 回调 on_link(True/False)，连接建立或断开时各调一次，用来刷屏
    _already_started : start_service() 已经开过广播，这里不要再来一遍
    """
    global _serving, _rxbuf, _disc_ms, _ever_rx, _need_adv, _conn
    # _need_adv / _conn 必须一起声明：下面断开分支要给它们赋值，
    # 少写一个就会变成局部变量，函数一跑就 UnboundLocalError，
    # 服务线程当场死掉 —— 表现就是"点进蓝牙下载马上就退出"。
    if not _already_started:
        if not start():
            print("启动失败，无法进入 BLE 下载模式")
            return False
    _serving = True
    _disc_ms = 0
    _ever_rx = False
    print("BLE 下载模式已开：%s，等待网页连接…" % _name)
    print("脚本版本:", _VER)

    key_down_ms = None
    mode_raw = False
    pending = bytearray()
    last_rx = time.ticks_ms()
    connected_prev = False
    last_boot_try = 0

    while _serving:
        # 电脑断开后不立刻收摊：宽限 1.5 秒，期间重连就当没断过。
        # 米思齐常"连上→发现没服务→马上断开重连"，一刀切会把刚开的页面打死。
        if _disc_ms and time.ticks_diff(time.ticks_ms(), _disc_ms) > 1500:
            # 电脑断开不等于用户要关蓝牙：米思齐上传脚本和打开串口监视器
            # 是两个阶段，中间会自己断开重连一次。这里收摊的话，程序刚上传完
            # 连接就没了，串口监视器挂上去一个字都收不到。
            # 真正的"关掉蓝牙"由下面那条 #LETU-BYEBYE 命令触发（米思齐点断开时发）。
            print("电脑断开，等重连")
            _conn = None
            connected_prev = False
            _disc_ms = 0
            _ever_rx = False
            _need_adv = True
        # 米思齐点「断开」时先发这条暗号再关连接，这样"用户要关"和
        # "网页自己重连"能分得清，不会互相误杀。（真正的判断在下面 data 处）
        pass
        pump()      # 断开后在这里把广播补回来
        # 把攒着的 print 补发出去：用户程序 5ms 一次的打印全靠这里成批发，
        # 不然它们会一直躺在 _tx_pend 里，看着就是"连着却没数据"。
        try:
            _flush_tx()
        except Exception:
            pass
        # 刚连上：先吐一次欢迎语 + 普通提示符，让等候 ">>>" 的上传工具能立刻过关。
        # 这里不能靠 _conn 判断是否已连接：这块 NimBLE 常漏报 CONNECT(1)，
        # 而对方要先看到 ">>>" 才发命令，互相等就死锁。改成按节奏试发，
        # 发成功（_send 会把 _conn 补上）才算连上。
        if not connected_prev:
            now_ms = time.ticks_ms()
            if time.ticks_diff(now_ms, last_boot_try) > 400:
                last_boot_try = now_ms
                _send(_BANNER + b">>> ")
                if _conn is not None:
                    connected_prev = True
                    mode_raw = False
                    pending = bytearray()
                    if on_link is not None:
                        try:
                            on_link(True)
                        except Exception:
                            pass
        elif _conn is None and connected_prev:
            connected_prev = False
            mode_raw = False
            pending = bytearray()
            if on_link is not None:
                try:
                    on_link(False)
                except Exception:
                    pass

        # 长按退出键 → 关掉下载模式，回到菜单（必须放在 continue 之前）
        if key_pin is not None:
            try:
                if key_pin.value() == 0:
                    if key_down_ms is None:
                        key_down_ms = time.ticks_ms()
                    elif time.ticks_diff(time.ticks_ms(), key_down_ms) > key_long_ms:
                        print("长按退出，关闭下载模式")
                        break
                else:
                    key_down_ms = None
            except Exception:
                key_pin = None

        # 把 IRQ 收到的字节搬出来
        n = len(_rxbuf)
        if n == 0:
            time.sleep_ms(5)
            continue
        data = bytes(_rxbuf[:n])
        _rxbuf = _rxbuf[n:]          # bytearray 不支持 del 切片，用重新绑定
        last_rx = time.ticks_ms()
        # 用户点「断开」时前端先发这条暗号。必须在这一批 data 里查：
        # 之前是在循环开头查 _rxbuf，可数据已经被搬到这里并清空了，
        # 永远查不到 —— 所以点了断开、广播还一直在发。
        if b"#LETU-BYEBYE" in data:
            print("电脑点了断开，关闭蓝牙服务")
            # 必须在这里也调一次 _bye_hit()：正常路径是写入中断先认出暗号，
            # 但 gatts_read 失败、或暗号被拆在两个包里时中断认不到，
            # 只有 run() 线程能拼齐。若只置 _serving 不置 _bye，
            # 菜单的 pump() 就认为"只是电脑临时断开、该补广播"，
            # 每帧都去 _start_adv()，失败重试一次就是 750ms 的阻塞，
            # 主线程被反复拖住 —— 蜂鸣器断续、屏幕字画不全。
            try:
                _bye_hit()
            except Exception:
                pass
            _serving = False
            break
        if _debug:
            print("[rx] 收到 %dB: %s" % (len(data), data.hex()))

        for b in data:
            code = b if isinstance(b, int) else ord(b)
            if code == 0x01:                      # Ctrl-A 进 raw
                mode_raw = True
                pending = bytearray()
                _send(_RAW_PROMPT)
            elif code == 0x02:                    # Ctrl-B 回普通
                mode_raw = False
                pending = bytearray()
                _send(_BANNER + b">>> ")
            elif code == 0x03:                    # Ctrl-C 中断
                pending = bytearray()
                if mode_raw:
                    _send(b"\r\n")
                else:
                    _send(b"\r\n>>> ")
            elif code == 0x04:                    # Ctrl-D 执行
                if mode_raw:
                    cmd = bytes(pending)
                    pending = bytearray()
                    if not cmd.strip():
                        # raw 模式下空 Ctrl-D：上传收尾。米思齐传完 /task/tN.py
                        # 就走这一步，这里必须把程序跑起来，否则"上传成功但
                        # 串口一个字都没有"。
                        started = _start_main_bg()
                        _btlog("ctrl-d(raw) start=%s" % started)
                        _send(b"\x04\x04>")
                    else:
                        o, e = _exec(cmd)
                        _send(o + b"\x04" + e + b"\x04" + b">")
                else:
                    # 普通模式 Ctrl-D：米思齐上传完就发这一个字节。
                    # 以前这里 machine.reset()，一重启蓝牙链路就断，米思齐
                    # 上面还挂着"已连接"，实际一个字节都收不到 —— 这就是
                    # "程序运行没数据"的根子。现在不重启：把刚传进来的
                    # /main.py 丢到后台线程跑，连接保持，print 继续回传。
                    pending = bytearray()
                    if _start_main_bg():
                        _send(b"\r\nrun main.py\r\n")
                        print("[ble] main.py 后台启动")
                    else:
                        _send(b"\r\n>>> ")
            elif code in (0x0d, 0x0a):
                if mode_raw:
                    pending.extend(bytes((code,)))
                else:
                    cmd = bytes(pending)
                    pending = bytearray()
                    if cmd.strip():
                        o, e = _exec(cmd)
                        _send(o + e + b">>> ")
                    else:
                        _send(b">>> ")
            else:
                pending.extend(bytes((code,)))

        if idle_limit_ms and time.ticks_diff(time.ticks_ms(), last_rx) > idle_limit_ms and _conn is None:
            break
    return True


def diag():
    print("--- ble_repl 体检 ---")
    print("1 BLE 对象     :", _ble is not None)
    if _ble is not None:
        try:
            print("2 协议栈 MAC   :", _ble.config("mac"))
        except Exception as e:
            print("2 协议栈 MAC   :", False, e)
    print("3 特征值句柄   : tx=%s rx=%s" % (_tx_handle, _rx_handle))
    print("4 正在广播     :", _adv_ok, "| 设备名:", _name)
    print("5 当前连接     :", _conn, "| 服务中:", _serving)
    print("6 待处理字节   :", len(_rxbuf))
    print("7 事件记录     :", _evs[-12:])
    print("--- 结束 ---")
