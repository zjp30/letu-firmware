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
_debug = False         # 关掉逐包日志：每收一包都往 USB 打印会拖慢蓝牙上传
_VER = "ble_repl v4（v4 = 长按 D46 可退出下载模式）"   # 打印在终端，方便确认板子里跑的是哪一版

_BTLOG = "/btlog.txt"


def _btlog(msg):
    """诊断日志开关。默认关掉：每写一条都要动 flash，上传时来回写会明显拖慢。
    要排故障时把下面 return 那行注释掉，就会记到 /btlog.txt。"""
    return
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


def _start_adv():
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
    global _conn
    if _tx_handle is None or _ble is None:
        if _debug:
            print("[tx] 跳过：tx=%s" % (_tx_handle,))
        return
    h = _conn if _conn is not None else 1
    n = _mtu
    for i in range(0, len(data), n):
        part = data[i:i + n]
        ok = False
        for attempt in range(3):
            try:
                _ble.gatts_notify(h, _tx_handle, part)
                ok = True
                if _conn is None:
                    _conn = h
                    _btlog("tx first OK h=%d mtu=%d" % (h, n))
                break
            except Exception as e:
                # OSError(12)=ENOMEM：协议栈的发送缓冲被写满了。
                # 一个 50KB 脚本按 244 字节连续 notify 两百多包，中间不让一下
                # 必然满；以前一报错就 break，长输出只能发出去开头一点点，
                # 表现就是"连上了但串口里几乎没东西"。
                if _conn is not None:
                    _btlog("tx busy @%d try%d %r" % (i, attempt, e))
                time.sleep_ms(40)
        if not ok:
            break
        # 只有一次要发多包时才让步。上传脚本时板子每收一块只回 3 个字节，
        # 单包也硬等 6ms 的话，两千多块累计就是十几秒 —— 这就是
        # "加了限流之后上传反而变慢" 的原因。
        if len(data) > n:
            time.sleep_ms(6)
    if _debug:
        print("[tx] 通知 %d 字节 mtu=%d" % (len(data), n))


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
    _send(buf)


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
# 用户主动「断开」或关蓝牙后置真：表示这是"彻底关"，pump() 不许再自作主张补广播。
# 以前只有 stop() 里赋值、没有任何地方读它，于是断开几秒后广播又被 pump() 拉起来，
# 板子重新变成可搜索状态，屏幕也跟着回到"蓝牙下载/等电脑连接"那一屏。
_need_adv_off = False


def pump():
    """在中断之外补广播。断开时把 _need_adv 置位，由主循环或状态查询补上。

    以前是在 _IRQ_CENTRAL_DISCONNECT 里直接 _start_adv()，被 try 吞掉异常，
    表现就是断开后不再广播、扫不到设备、标题栏永远 OFF，重连也连不回来。

    有两点必须躲开：
    1. gap_advertise 在 IRQ 上下文里调不动，得挪到主循环；
    2. 断开瞬间重开广播，NimBLE 会返回成功但实际没发出去（扫描扫不到），
       所以断开后先等 _ADV_DELAY_MS 让链路资源释放再重开。
    """
    global _need_adv, _adv_ok, _adv_ts
    if _need_adv_off:
        # 用户点了「断开」/「关闭蓝牙」：这是彻底关，不再自动补广播。
        _need_adv = False
        return
    if not _need_adv:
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
        ok = _start_adv()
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
    global _conn, _mtu, _rxbuf, _need_adv, _adv_ts, _serving, _disc_ms, _ever_rx
    try:
        if len(_evs) < 40:
            _evs.append((event, data[0] if data else -1))
    except Exception:
        pass
    if event == _IRQ_CENTRAL_CONNECT:
        _conn = data[0]
        _disc_ms = 0
        _rxbuf = bytearray()
        _btlog("conn %s" % (data[0],))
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
            _btlog("probe disconnect, keep waiting")
            return
        _disc_ms = time.ticks_ms()
        _need_adv = False
        _btlog("disconnect")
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
            if _debug:
                print("[rx irq] handle=%s %dB" % (data[1], len(chunk)))
        elif _debug:
            print("[rx irq] handle=%s 空（可能是别的特征值）" % (data[1],))


def start(name_prefix=None):
    """只做初始化和广播，不阻塞。"""
    global _ble, _tx_handle, _rx_handle, _need_adv_off
    # 重新开蓝牙：解掉"彻底关"的锁，否则 pump() 永远拒绝补广播，
    # 表现就是点了「蓝牙下载」屏幕显示在广播、电脑却搜不到。
    _need_adv_off = False
    if _ble is not None and _adv_ok:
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
    _btlog("adv name=%s ok=%s tx=%s rx=%s" % (_name, ok, _tx_handle, _rx_handle))
    return ok


_svc_on = False


def start_service(idle_limit_ms=0):
    """在后台线程里起 REPL 服务，让米思齐发进来的命令真的被执行。

    以前菜单「蓝牙调试→打开」和 boot.py 开机分支只调 start()：
    只广播 + 把 print 镜像出去，没人读 _rxbuf、没人应答 Ctrl-A。
    米思齐连上后先在串口上找 ">>>"，板子一声不吭，于是表现为
    “连着但一个字节都收不到”。这里补上真正的服务线程。
    """
    global _svc_on, _serving
    if _svc_on:
        return True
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
    global _svc_on, _tx_handle, _rx_handle, _mtu, _need_adv, _need_adv_off
    _serving = False
    _disc_ms = 0
    _ever_rx = False
    # 用户主动断开/关蓝牙 = 彻底关：把"待补广播"按死，pump() 不许再把广播拉起来。
    # 不清这一笔，断开两三秒后广播会自己回来，板子又变成可搜索状态，
    # 屏幕也跟着跳回"蓝牙下载/等电脑连接"。
    _need_adv_off = True
    _need_adv = False
    # 这几项必须一起清：只清 _ble 不清 _svc_on，下次 start_service() 会
    # 立刻 return True 假成功 —— 页面显示“已开启”但一点广播都不发，
    # 表现就是“串口又没数据”。句柄不清，重新注册服务后也可能用旧句柄发。
    _svc_on = False
    _tx_handle = None
    _rx_handle = None
    _mtu = 20
    b = _ble
    try:
        if b:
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
                    time.sleep_ms(120)
            except Exception:
                pass
            # 不再 active(False)：关栈之后重新开，在这块固件上第二次经常
            # 起不来（搜不到设备 / 连上没服务）。停广播 + 踢掉连接已经
            # 满足"关闭"语义——扫不到、也连不上，但栈还在，下次秒开。
            # 连停三次再确认：NimBLE 有时候第一次 gap_advertise(None)
            # 返回成功但实际还在发包，隔一会儿补一刀才真停。
            for _i in range(3):
                try:
                    b.gap_advertise(None)
                except Exception:
                    pass
                time.sleep_ms(80)
    finally:
        # 不清 _ble：协议栈留着待命，下次 start() 只需重新注册服务 + 广播，
        # 几十毫秒就绪。关掉再建一次的话，第二次经常起不来看起来就是"连不上"。
        _conn = None
        _adv_ok = False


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
_last_slot = 0          # 本次上传装进的任务号（0 = 不是任务程序），回包时用它报"已存到任务N"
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


def _mark_current(path):
    """把刚拿到的程序标成"当前任务"，让菜单「运行任务」直接跑它。

    USB 上传是"复位 → boot.py 的 _install() 装槽位并写 /cur_task.txt"，
    蓝牙上传不走那条路：米思齐直接写 /task/tN.py，然后 Ctrl-D 让它跑。
    少了这一笔，四宫格光标虽停在「运行任务」，run_task() 读到的还是上一次的
    cur_task，一按确定就跑到旧槽位去了。
    """
    try:
        if not path or not path.startswith("/task/t") or not path.endswith(".py"):
            return
        n = int(path[7:-3])
        if n < 1 or n > 12:
            return
        f = open("/cur_task.txt", "w")
        f.write(str(n))
        f.close()
        _btlog("cur_task -> %d" % n)
    except Exception:
        pass


_MARK = "LETU-TASK-SLOT:"
_TASK_MAX = 12


def _install_main_task():
    """把 /main.py 装进任务槽（与 boot.py 的 _install 同一口径）。

    蓝牙直连上传写的是 /main.py，收尾的 Ctrl-D 只会走 _start_main_bg() 直接
    exec，根本经过 boot.py —— 于是"传完没蜂鸣、/task 里也没有槽位"，用户
    看到的是一份跑起来的程序却没有对应任务。这里把装槽位这一步补上，
    让"占槽位 + 蜂鸣 + 跑起来"在同一次上传里完成，不用重启、不断蓝牙。

    返回装好的任务号；不是任务程序就返回 None（行为与 boot.py 一致）。
    """
    try:
        src = open("/main.py").read()
    except Exception:
        return None
    n = 0
    for line in src.split("\n"):
        if line.startswith("# " + _MARK):
            try:
                n = int(line.split(":", 1)[1].strip())
            except Exception:
                n = 0
            break
    if n < 1 or n > _TASK_MAX:
        return None
    p = "/task/t%d.py" % n
    try:
        try:
            os.mkdir("/task")
        except Exception:
            pass
        f = open(p, "w")
        f.write(src)
        f.close()                      # 必须关，否则内容还在缓存里
        f = open(p)
        back = f.read()
        f.close()
        if back != src:                # 按内容回读比对，中文多字节也不会误判
            _btlog("install verify fail t%d" % n)
            return None
        try:
            os.remove("/main.py")
        except Exception:
            pass
        f = open("/cur_task.txt", "w")
        f.write(str(n))
        f.close()
        # 蜂鸣交给调用方在回包之后播放：beep 是软件方波忙等 300ms 左右，
        # 放在这里会让米思齐多等一个「回包超时窗口」，上传后就显得卡一下。
        _btlog("install ok t%d %dB" % (n, len(src)))
        return n
    except Exception as e:
        _btlog("install fail %r" % (e,))
        return None


def _start_main_bg():
    """/main.py 丢后台线程跑，绝不重启 —— 一重启蓝牙就断，米思齐立刻没数据。

    程序里的 print 走全局 _tee（蓝牙下载/蓝牙调试打开时装的），
    所以后台跑起来之后串口监视器能一直看到输出。
    """
    global _main_bg_on, _upload_done, _last_slot
    # 每次上传收尾都必须重新看一遍刚写进来的程序。以前这里第一行就是
    # "if _main_bg_on: return True"，只要之前跑过一次裸程序，这个标志就一直是
    # True，之后每次上传都直接返回：不装槽位、不蜂鸣、/task 里也没有新文件，
    # 屏幕上看着就是"上传成功了但什么都没发生"，一直到整机复位才好。
    _last_slot = 0
    # 先装槽位：/main.py 带 "# LETU-TASK-SLOT:N" 就落成 /task/tN.py 并蜂鸣，
    # 让屏幕上"程序应用"里立刻多出这个任务；不是任务程序则原样返回。
    _slot = None
    try:
        _slot = _install_main_task()
    except Exception:
        _slot = None
    if _slot:
        # 任务程序：装进槽位、蜂鸣、退回「程序应用」就够了，不自动执行。
        # 以前这里顺手 exec，屏幕上能看到程序在跑，但米思齐的串口监视器是空的
        # —— 程序几百毫秒就跑完了，等它"传完→断开→再连"切过去，一个字都没有；
        # 而且和菜单里那个任务重复，看着像"传完自己乱跑"。学生按「运行任务」
        # 再跑，串口早就连上了，输出一条不丢。
        _last_slot = _slot
        _upload_done = True
        _btlog("task %d saved, not running" % _slot)
        return True
    src, path = _pick_program()
    if src is None:
        _btlog("main: 没找到程序")
        return False
    # 米思齐蓝牙直传时 /main.py 不一定存在：程序已经被它直接写进 /task/tN.py，
    # 这一份本来就在槽位里，只需要标记当前任务 + 蜂鸣 + 等手动运行，
    # 不能再丢线程 exec —— 那又回到"传完自己跑、串口一个字都没有"。
    if path.startswith("/task/t") and path.endswith(".py"):
        try:
            _n = int(path[7:-3])
        except Exception:
            _n = 0
        if 1 <= _n <= _TASK_MAX:
            _mark_current(path)
            _last_slot = _n
            _upload_done = True
            _btlog("task %d already in slot, not running" % _n)
            return True
    if _main_bg_on:
        # 已经在跑的裸程序不重复起线程，但上面的槽位判断已经做过了，
        # 不会再把"该装槽位"的上传吞掉。
        return True
    _btlog("main: 运行 %s %dB tee=%s tx=%s" % (path, len(src), _tee_installed, _tx_handle))
    _mark_current(path)
    g = {"__name__": "__main__"}
    try:
        g["print"] = make_tee_print()
    except Exception:
        pass

    def _w():
        global _main_bg_on
        try:
            exec(compile(src, "<main>", "exec"), g)
        except Exception as e:
            try:
                sys.print_exception(e)
            except Exception:
                pass
        # 裸程序跑完就把标志放下：以前它一直是 True，跑过一次之后
        # 后面上传的程序再也不会被起线程，也不会被装进槽位。
        _main_bg_on = False

    try:
        import _thread
        try:
            _thread.stack_size(12 * 1024)
        except Exception:
            pass
        _thread.start_new_thread(_w, ())
        _main_bg_on = True
        _upload_done = True
        return True
    except Exception as e:
        if _debug:
            print("[ble] 起 main 线程失败:", e)
        return False


def run(idle_limit_ms=0, key_pin=None, key_long_ms=800, on_link=None, _already_started=False):
    """阻塞服务：把 BLE 当串口 REPL。

    idle_limit_ms : 超过这么久没有连接/收发就自动退出（0 = 不退出）
    key_pin       : 给一个 Pin，长按 key_long_ms 也能退出（菜单里当“关闭”键用）
    on_link       : 回调 on_link(True/False)，连接建立或断开时各调一次，用来刷屏
    _already_started : start_service() 已经开过广播，这里不要再来一遍
    """
    global _serving, _rxbuf, _disc_ms, _ever_rx, _need_adv, _conn, _upload_done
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
    # 启动这三行只写 btlog，不打到 USB 串口：开蓝牙时串口监视器里冒出
    # "设备名/下载模式已开/脚本版本"会让人以为程序自己进了下载模式。
    _btlog("run start name=%s" % _name)
    _btlog("ver %s" % _VER)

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
            # 700ms 试发一次就够：没连接时 gatts_notify 全是无效调用，
            # 400ms 一次等于每秒多两三次空转，配对时容易和设备扫描抢资源。
            if time.ticks_diff(now_ms, last_boot_try) > 700:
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
            # 10ms 一轮：数据是中断先塞进 _rxbuf 的，这里只是搬走，不用 5ms 抢。
            # 5ms 时空转 200 次/秒，和屏幕刷新、任务线程抢 CPU，配对刚连上会顿。
            time.sleep_ms(10)
            continue
        data = bytes(_rxbuf[:n])
        _rxbuf = _rxbuf[n:]          # bytearray 不支持 del 切片，用重新绑定
        last_rx = time.ticks_ms()
        # 用户点「断开」时前端先发这条暗号。必须在这一批 data 里查：
        # 之前是在循环开头查 _rxbuf，可数据已经被搬到这里并清空了，
        # 永远查不到 —— 所以点了断开、广播还一直在发。
        if b"#LETU-BYEBYE" in data:
            print("电脑点了断开，关闭蓝牙服务")
            _serving = False
            break
        if _debug:
            print("[rx] 收到 %dB: %s" % (len(data), data.hex()))

        for b in data:
            code = b if isinstance(b, int) else ord(b)
            if code == 0x01:                      # Ctrl-A 进 raw
                mode_raw = True
                pending = bytearray()
                # 新的一轮上传开始了：把上一轮的完成标志清掉，
                # 否则菜单那边会把它当成"这一轮也传完了"。
                _upload_done = False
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
                        # 回包先出去，再响：蜂鸣是忙等方波，先响会把回包拖慢
                        if started and _last_slot:
                            try:
                                import menu
                                menu.beep("done")
                            except Exception:
                                pass
                    else:
                        o, e = _exec(cmd)
                        _send(o + b"\x04" + e + b"\x04" + b">")
                else:
                    # 普通模式 Ctrl-D：米思齐上传完就发这一个字节。
                    # 以前这里 machine.reset()，一重启蓝牙链路就断，米思齐
                    # 上面还挂着"已连接"，实际一个字节都收不到。
                    # 现在：任务程序只装槽位（回一句"已存到任务N"），不自动跑；
                    # 不带任务标记的裸程序才丢后台线程跑，保持连接。
                    pending = bytearray()
                    if _start_main_bg():
                        if _last_slot:
                            _send(b"\r\ntask %d saved\r\n" % _last_slot)
                            print("[ble] 任务 %d 已入槽位，等待手动运行" % _last_slot)
                        else:
                            _send(b"\r\nrun main.py\r\n")
                            print("[ble] main.py 后台启动")
                        # 先回包再蜂鸣：beep 忙等约 300ms，放前面会让米思齐
                        # 多等一个超时窗口，上传收尾就显得卡顿。
                        if _last_slot:
                            try:
                                import menu
                                menu.beep("done")
                            except Exception:
                                pass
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
