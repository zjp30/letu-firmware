# menutask.py —— MenuTask 库的 Python 版（1:1 对应 libraries/MenuTask/MenuTask.cpp）
#
# 生成代码里的调用名字和 C++ 完全一致，学生看 Arduino 版教程能直接对上：
#   letu_menu.Menu_Init(u8g2)
#   letu_menu.SetMenuNote(0, "备注")
#   letu_menu.RegisterTaskCallback(0, Task1)
#   letu_menu.Key_Scan() / Menu_Draw(u8g2) / RunSelectedTask(u8g2)
#
# 按键沿用原库：KEY_UP=GPIO0(BOOT)、KEY_UP_DOWN=GPIO48、KEY_OK_BACK=GPIO46
#   KEY_UP        上一项
#   KEY_UP_DOWN   下一项
#   KEY_OK_BACK   短按=进入/执行，长按(>=600ms)=从子菜单退回
#
# 任务函数由积木生成，签名是 def Task1(u8g2):  —— 和执行时传进去的屏幕对象是同一个。
import machine
import time

KEY_UP = 0
KEY_UP_DOWN = 48
KEY_OK_BACK = 46

MENU_ITEM_NUM = 8
SUB_MENU_ITEM_NUM = 8
SHOW_LINE = 4
TIP_DURATION = 300

menuList = ["任务一", "任务二", "任务三", "任务四",
            "任务五", "任务六", "任务七", "任务八"]
menuNote = [""] * MENU_ITEM_NUM

taskCallbacks = [None] * MENU_ITEM_NUM
selectIndex = 0
viewOffset = 0
menuRun = True
selectTask = -1
taskExecuted = False
tipActive = False
tipIndex = -1
tipTime = 0
showMenu = True

inSubMenu = False
subMenuParentIndex = -1
subMenuList = [[None] * SUB_MENU_ITEM_NUM for _ in range(MENU_ITEM_NUM)]
subMenuNote = [[""] * SUB_MENU_ITEM_NUM for _ in range(MENU_ITEM_NUM)]
subMenuCount = [0] * MENU_ITEM_NUM
subTaskCallbacks = [[None] * SUB_MENU_ITEM_NUM for _ in range(MENU_ITEM_NUM)]
subSelectIndex = 0
subViewOffset = 0
subTaskSelect = -1

keyDelay = 200
keyTime1 = 0
keyTime2 = 0
keyTime3 = 0
_boot_ts = 0
_pins = {}


def _pin(n):
    p = _pins.get(n)
    if p is None:
        p = machine.Pin(n, machine.Pin.IN, machine.Pin.PULL_UP)
        _pins[n] = p
    return p


def _low(n):
    try:
        return _pin(n).value() == 0
    except Exception:
        return False


def Menu_Init(u8g2=None):
    global _boot_ts
    if u8g2 is not None:
        try:
            u8g2.enableUTF8Print()
            u8g2.setFontPosTop()
        except Exception:
            pass
    _pin(KEY_UP_DOWN)
    _pin(KEY_OK_BACK)
    _pin(KEY_UP)
    _boot_ts = time.ticks_ms()


def Key_Scan():
    global selectIndex, viewOffset, keyTime1, keyTime2, keyTime3
    global inSubMenu, subMenuParentIndex, subViewOffset, subSelectIndex
    global selectTask, subTaskSelect, menuRun, taskExecuted
    global tipActive, tipIndex, tipTime

    if not showMenu:
        return
    now = time.ticks_ms()

    # ---- 上一项 ----
    if (time.ticks_diff(now, _boot_ts) > 1000) and _low(KEY_UP) \
            and time.ticks_diff(now, keyTime3) > keyDelay:
        keyTime3 = now
        if menuRun:
            if not inSubMenu:
                selectIndex -= 1
                if selectIndex < 0:
                    selectIndex = MENU_ITEM_NUM - 1
                if selectIndex < viewOffset:
                    viewOffset = selectIndex
                if selectIndex >= viewOffset + SHOW_LINE:
                    viewOffset = selectIndex - SHOW_LINE + 1
            else:
                if subMenuParentIndex >= 0 and subMenuCount[subMenuParentIndex] > 0:
                    subSelectIndex -= 1
                    if subSelectIndex < 0:
                        subSelectIndex = subMenuCount[subMenuParentIndex] - 1
                    if subSelectIndex < subViewOffset:
                        subViewOffset = subSelectIndex
                    if subSelectIndex >= subViewOffset + SHOW_LINE:
                        subViewOffset = subSelectIndex - SHOW_LINE + 1

    # ---- 下一项 ----
    if _low(KEY_UP_DOWN) and time.ticks_diff(now, keyTime1) > keyDelay:
        keyTime1 = now
        if menuRun:
            if not inSubMenu:
                selectIndex += 1
                if selectIndex >= MENU_ITEM_NUM:
                    selectIndex = 0
                if selectIndex >= viewOffset + SHOW_LINE:
                    viewOffset = selectIndex - SHOW_LINE + 1
                if selectIndex < viewOffset:
                    viewOffset = selectIndex
            else:
                if subMenuParentIndex >= 0 and subMenuCount[subMenuParentIndex] > 0:
                    subSelectIndex += 1
                    if subSelectIndex >= subMenuCount[subMenuParentIndex]:
                        subSelectIndex = 0
                    if subSelectIndex >= subViewOffset + SHOW_LINE:
                        subViewOffset = subSelectIndex - SHOW_LINE + 1
                    if subSelectIndex < subViewOffset:
                        subViewOffset = subSelectIndex

    # ---- 确定 / 返回 ----
    if _low(KEY_OK_BACK):
        if keyTime2 == 0:
            keyTime2 = now
    elif keyTime2 != 0:
        press = time.ticks_diff(now, keyTime2)
        keyTime2 = 0
        if press >= 600:
            if inSubMenu and menuRun:
                inSubMenu = False
                subMenuParentIndex = -1
                subViewOffset = 0
        elif press > 50:
            if menuRun:
                if not inSubMenu:
                    if subMenuCount[selectIndex] > 0:
                        inSubMenu = True
                        subMenuParentIndex = selectIndex
                        subSelectIndex = 0
                        subViewOffset = 0
                    else:
                        selectTask = selectIndex
                        menuRun = False
                        taskExecuted = False
                        tipActive = True
                        tipIndex = selectIndex
                        tipTime = now
                else:
                    selectTask = subMenuParentIndex
                    subTaskSelect = subSelectIndex
                    menuRun = False
                    taskExecuted = False
                    tipActive = True
                    tipIndex = subSelectIndex
                    tipTime = now
            else:
                # 任务执行中按键 = 中断任务、回菜单
                selectTask = -1
                subTaskSelect = -1
                menuRun = True

    if tipActive and time.ticks_diff(now, tipTime) > TIP_DURATION:
        tipActive = False
        tipIndex = -1


def Menu_Draw(u8g2):
    u8g2.clearBuffer()
    for i in range(SHOW_LINE):
        idx = (subViewOffset if inSubMenu else viewOffset) + i
        y = i * 16
        if not inSubMenu:
            if idx >= MENU_ITEM_NUM:
                break
            if idx == selectIndex:
                u8g2.drawBox(0, y, 128, 16)
                u8g2.setDrawColor(0)
            else:
                u8g2.setDrawColor(1)
            u8g2.drawUTF8(12, y + 2, menuList[idx])
            if tipActive and idx == tipIndex:
                u8g2.drawBox(64, y, 62, 16)
                u8g2.setDrawColor(1 if idx == selectIndex else 0)
            else:
                u8g2.setDrawColor(0 if idx == selectIndex else 1)
            u8g2.drawUTF8(64, y + 2, menuNote[idx])
        else:
            if subMenuParentIndex < 0 or idx >= subMenuCount[subMenuParentIndex]:
                break
            if idx == subSelectIndex:
                u8g2.drawBox(0, y, 128, 16)
                u8g2.setDrawColor(0)
            else:
                u8g2.setDrawColor(1)
            name = subMenuList[subMenuParentIndex][idx]
            u8g2.drawUTF8(12, y + 2, name if name else "")
            if tipActive and idx == tipIndex:
                u8g2.drawBox(64, y, 62, 16)
                u8g2.setDrawColor(1 if idx == subSelectIndex else 0)
            else:
                u8g2.setDrawColor(0 if idx == subSelectIndex else 1)
            u8g2.drawUTF8(64, y + 2, subMenuNote[subMenuParentIndex][idx])


def SetMenuNote(idx, text):
    if 0 <= idx < MENU_ITEM_NUM:
        menuNote[idx] = str(text)[:15]


def RegisterTaskCallback(idx, cb):
    if 0 <= idx < MENU_ITEM_NUM:
        taskCallbacks[idx] = cb


def SetSubMenuName(parentIdx, subIdx, name):
    if 0 <= parentIdx < MENU_ITEM_NUM and 0 <= subIdx < SUB_MENU_ITEM_NUM:
        subMenuList[parentIdx][subIdx] = str(name)
        if subIdx + 1 > subMenuCount[parentIdx]:
            subMenuCount[parentIdx] = subIdx + 1


def SetSubMenuNote(parentIdx, subIdx, text):
    if 0 <= parentIdx < MENU_ITEM_NUM and 0 <= subIdx < SUB_MENU_ITEM_NUM:
        subMenuNote[parentIdx][subIdx] = str(text)[:15]


def RegisterSubTaskCallback(parentIdx, subIdx, cb):
    if 0 <= parentIdx < MENU_ITEM_NUM and 0 <= subIdx < SUB_MENU_ITEM_NUM:
        subTaskCallbacks[parentIdx][subIdx] = cb


def RunSelectedTask(u8g2):
    global selectTask, subTaskSelect, taskExecuted, menuRun, showMenu
    global inSubMenu, subMenuParentIndex, subViewOffset
    if selectTask == -1 or taskExecuted:
        return
    if inSubMenu:
        if subTaskSelect != -1 and subTaskCallbacks[selectTask][subTaskSelect]:
            subTaskCallbacks[selectTask][subTaskSelect](u8g2)
        inSubMenu = False
        subMenuParentIndex = -1
        subViewOffset = 0
    else:
        cb = taskCallbacks[selectTask] if 0 <= selectTask < MENU_ITEM_NUM else None
        if cb:
            cb(u8g2)
    taskExecuted = True
    selectTask = -1
    subTaskSelect = -1
    menuRun = True
    showMenu = True
