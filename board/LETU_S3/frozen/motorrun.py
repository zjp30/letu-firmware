# motorrun.py —— LetuMotorRun 的 Python 版
# 底层硬件全部走 letu 这个 C 模块，这里只做一个“和原 C 库同名同语义”的皮，
# 方便学生从 Arduino 写法直接过渡：
#   MotorRun().motorControl(1, 60)   <=>  letu.motor(1, 60)
# 光电标定值和阈值存在 /light_cal.json（原来的 EEPROM 地址换成了 JSON）。
import letu, json, time

_CAL_FILE = "/light_cal.json"

# cal[group][id] = [min, max]，未标定时退化为 0..4095（原库的默认值）
_cal = {"A": [[0, 4095] for _ in range(4)], "B": [[0, 4095] for _ in range(4)]}
_thr = {"A": [50, 50, 50, 50], "B": [50, 50, 50, 50]}


def _load():
    global _cal, _thr
    try:
        with open(_CAL_FILE) as f:
            d = json.load(f)
        if "cal" in d:
            _cal = d["cal"]
        if "thr" in d:
            _thr = d["thr"]
    except Exception:
        pass


def _save():
    try:
        with open(_CAL_FILE, "w") as f:
            json.dump({"cal": _cal, "thr": _thr}, f)
    except Exception:
        pass
    _push_cal()


def _g(g):
    return "B" if g else "A"


def _push_cal():
    """把校准值同步给 C 端巡线：letu.line_four_junction 等函数在 C 里自己算 0~100，
    拿不到 Python 的 _cal，所以每次加载/保存后下发一次。"""
    try:
        for g in (0, 1):
            for i in range(4):
                lo, hi = _cal[_g(g)][i]
                letu.light_calib(g, i, int(lo), int(hi))
    except Exception:
        pass


# ---------------- 电机 ----------------
# 方向统一在这里配置：1 = 正向，0 = 反向。
# 这台车 M2/M4 是镜像安装，所以默认给 (1, 0, 1, 0)，四轮物理上就是“同向”。
# 想改某一路，直接调用 setMotorDirection(2, 0/1)，代码里不必再写负号。
_DIR_FILE = "/motor_dir.json"


def _dir_load(which=1):
    """读 /motor_dir.json 里的“反向标记”，和屏幕「内置测试 → 马达 → 右轮反向」是同一个字段：
    1 = 反向（右轮默认就是反向，这样两轮才一起前进） / 0 = 正向。
    which: 0=左轮(M1/M3) 默认 0 正向 / 1=右轮(M2/M4) 默认 1 反向。"""
    key = "right" if which else "left"
    dflt = 1 if which else 0
    try:
        with open(_DIR_FILE) as f:
            d = json.load(f)
        return 1 if d.get(key, dflt) else 0
    except Exception:
        return dflt


def _dir_save(rev, which=1):
    """rev 是“是否反向”（0/1），原样存，左右两项互不覆盖。"""
    rev = 1 if rev else 0
    key = "right" if which else "left"
    dflt = 1 if which else 0
    d = {}
    try:
        with open(_DIR_FILE) as f:
            d = json.load(f)
    except Exception:
        d = {}
    if d.get(key, dflt) == rev:
        return
    d[key] = rev
    try:
        with open(_DIR_FILE, "w") as f:
            json.dump(d, f)
    except Exception:
        pass


def setAllMotorDirections(m1, m2, m3, m4):
    """m1..m4 是 dir 位（不是反向标记）。右轮镜像安装：dir=0 是物理正向，默认就取 0。
    flash 里统一存“反向标记” rev = 1 - dir，屏幕读的就是这一份。
    只有 letu.dir() 负责改方向，run12 / _run12 / c_run12 内部一律不取反。"""
    letu.dir(1, m1)
    letu.dir(2, m2)
    letu.dir(3, m3)
    letu.dir(4, m4)
    # 编码符号跟 dir 位配对：dir=1 记正、dir=0 记负（右侧镜像，默认 dir=0 -> -1）
    letu.enc_sign(1, 1 if m1 else -1)
    letu.enc_sign(3, 1 if m1 else -1)
    letu.enc_sign(2, 1 if m2 else -1)
    letu.enc_sign(4, 1 if m2 else -1)
    _dir_save(0 if m1 else 1, 0)
    _dir_save(0 if m2 else 1, 1)


def setMotorDirection(motorNo, forward):
    letu.dir(motorNo, forward)
    if motorNo == 1 or motorNo == 3:
        letu.enc_sign(1, 1 if forward else -1)
        letu.enc_sign(3, 1 if forward else -1)
        _dir_save(0 if forward else 1, 0)
    elif motorNo == 2 or motorNo == 4:
        letu.enc_sign(2, 1 if forward else -1)
        letu.enc_sign(4, 1 if forward else -1)
        _dir_save(0 if forward else 1, 1)


# ---------------- 起步速度（最小 PWM 补偿） ----------------
# 电池电压掉下来之后，速度 1~5 这种小 PWM 推不动电机，表现在“给了速度车不动”。
# 这里把非 0 的速度抬到 _dead 以上（0 仍然是真的 0，不会自己跑）。
# 值来自 修改数据 → 起步速度，存在 /motor_tune.json，默认 0 = 关闭补偿。
_TUNE_FILE = "/motor_tune.json"
_dead = 20


def _load_tune():
    global _dead
    try:
        with open(_TUNE_FILE) as f:
            _dead = max(0, min(40, int(json.load(f).get("dead", 20))))
    except Exception:
        _dead = 20
    try:
        letu.dead(_dead)      # 同步给 C 端闭环（巡线/编码/陀螺仪）
    except Exception:
        pass


def reload_tune():
    _load_tune()


def _map_spd(v):
    v = int(v)
    if v == 0 or _dead <= 0:
        return v
    a = -v if v < 0 else v
    if a < _dead:
        a = _dead
    return -a if v < 0 else a


def motorRun12(l, r):
    # 四路一律同号下发，右侧不再单独取反；哪一路物理反向由上面的方向设置负责。
    letu.motor(1, _map_spd(l))
    letu.motor(2, _map_spd(r))


def motorControl(motorNo, speed):
    letu.motor(motorNo, _map_spd(speed))

# ---------------- 底盘安装补偿（固定在驱动层，所有模块自动生效） ----------------
# 这台麦轮车右侧 M2/M4 是镜像安装：
#   电机：方向位翻成反向（dir=0），代码里四路一律同号，物理上就是同向
#   编码器：M2/M4 物理前进计数为负 -> 这里翻符号，让四路"前进都为正"
# 实测：四路同号 = 四轮同向直行；左正右负（M1/M3 正 + M2/M4 负）= 原地自转
# 注意：motorRun12 / _run12 / C 层 c_run12 里都不做任何方向取反，
# 哪一路物理反装只靠 letu.dir()（方向位）+ letu.enc_sign() 配对来纠正。
# 方向也从 flash 取：板载菜单改过右轮方向，程序里不写方向也照样生效
_load_tune()
_LV = _dir_load(0)          # 左轮反向标记（默认 0 正向）
_RV = _dir_load(1)          # 右轮反向标记（默认 1 反向：镜像安装，这样两轮一起前进）
# 反向标记 -> dir 位（rev = 1 - dir）
setAllMotorDirections(0 if _LV else 1, 0 if _RV else 1, 0 if _LV else 1, 0 if _RV else 1)

# ---------------- 蜂鸣器 ----------------
def MC_SPEAKER(msec=100, times=1):
    letu.beep(msec, times)


# ---------------- 光电 ----------------
def _value(group, sid):
    lo, hi = _cal[_g(group)][sid]
    span = hi - lo
    if span <= 0:
        return 0
    # letu.light 走 core0 的 5ms 快照（单次几 us），比 letu.adc 的 11 次现采（~610us）快两个数量级
    raw = letu.light(sid, group)
    if raw < 0:
        return -1
    v = int((raw - lo) * 100 / span)
    if v < 0:
        v = 0
    elif v > 100:
        v = 100
    return v


def _value_raw(group, sid):
    """低延迟版：读 core0 本拍瞬时值，不走 5 点中值。
    延迟 0~SENSOR_PERIOD_MS（平均 2.5ms），抖动比 _value 大。"""
    lo, hi = _cal[_g(group)][sid]
    span = hi - lo
    if span <= 0:
        return 0
    raw = letu.light_raw(sid, group)
    if raw < 0:
        return -1
    v = int((raw - lo) * 100 / span)
    if v < 0:
        v = 0
    elif v > 100:
        v = 100
    return v


def GetLightVal(sensorId):
    return _value(0, sensorId)


def GetLightValFast(sensorId):
    return _value_raw(0, sensorId)


def GetLightValFast_B(bId):
    return _value_raw(1, bId)


# ---------------- 光电滤波模式 ----------------
# 1 = 7 点中值滤波（默认，抗噪，延迟约 20ms）
# 0 = 本拍瞬时值（低延迟 0~5ms，抖动大）
# 切换后 A/B 两组一起生效，所有读光值的积木、巡线、标定都跟着变，不用改调用处。
def SetLightFilter(mode):
    try:
        return letu.light_filter(1 if int(mode) else 0)
    except Exception:
        return -1


def GetLightFilter():
    try:
        return letu.light_filter()
    except Exception:
        return -1


def GetLightVal_B(bId):
    return _value(1, bId)


def GetLightRaw(sensorId, group=0):
    return letu.adc(sensorId, group)


def GetThreshold(sensorId, group=0):
    return _thr[_g(group)][sensorId]


def SetThreshold(sensorId, value, group=0):
    _thr[_g(group)][sensorId] = int(value)
    _save()


def InitLightSensorCalib(logging=False):
    for i in range(4):
        lo, hi = _cal["A"][i]
        if hi <= lo:
            _cal["A"][i] = [0, 4095]
        if logging:
            print("A", i, _cal["A"][i])


def InitLightSensorCalib_B(logging=False):
    for i in range(4):
        lo, hi = _cal["B"][i]
        if hi <= lo:
            _cal["B"][i] = [0, 4095]
        if logging:
            print("B", i, _cal["B"][i])


def _scan(group, mode, speed, timeMs):
    """和原库一样的扫描：mode=0 前后各 timeMs；mode=1 右/左(2倍)/右

    积木下拉给过来的是字符串 "0"/"1"，这里必须先转 int，
    否则 `mode == 0` 永远不成立，两个选项都走"左右摆"。

    四路都要下发：这台车 M1/M3 是一侧、M2/M4 是另一侧，
    只给 run12 的 M1/M2 通电、后两轮被刹车，车会走形（看着像动作反了）。
    dir 位已经在 setAllMotorDirections 里补过镜像，所以同号＝四轮同向直行。
    """
    try:
        mode = int(mode)
    except Exception:
        mode = 0

    def _drive(l, r):
        letu.motor(1, l)
        letu.motor(2, r)
        letu.motor(3, l)
        letu.motor(4, r)

    lo = [4095] * 4
    hi = [0] * 4
    stages = [(1, timeMs), (-1, timeMs)] if mode == 0 else [(1, timeMs), (-1, timeMs * 2), (1, timeMs)]
    for d, ms in stages:
        s = speed * d
        if mode == 0:
            _drive(s, s)          # 前后退：四路同号＝四轮同向直行
        else:
            _drive(s, -s)         # 左右摆：左正右负＝原地自转
        t0 = time.ticks_ms()
        while time.ticks_diff(time.ticks_ms(), t0) < ms:
            for i in range(4):
                v = letu.adc(i, group)
                if v < 0:
                    continue
                if v < lo[i]:
                    lo[i] = v
                if v > hi[i]:
                    hi[i] = v
        _drive(0, 0)
        time.sleep_ms(100)
    return lo, hi


def CalLightSensor(mode, speed, timeMs, group=0):
    lo, hi = _scan(group, mode, speed, timeMs)
    g = _g(group)
    for i in range(4):
        _cal[g][i] = [lo[i], hi[i]]
        _thr[g][i] = (lo[i] + hi[i]) // 2
    _save()
    letu.beep(100, 2)
    print(g, "min", lo, "max", hi, "thr", _thr[g])
    return lo, hi


def CalLightSensor_B(mode, speed, timeMs):
    return CalLightSensor(mode, speed, timeMs, group=1)


_load()
_push_cal()
