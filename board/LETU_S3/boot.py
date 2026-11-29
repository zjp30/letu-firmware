# boot.py —— MicroPython 启动后第一个执行的用户脚本。
# 这里只写一行启动打点，配合 main.py 一起追"断电久置再上电偶发黑屏"。
# 诊断结束可以清空成原样（只有注释）。
import time

try:
    with open("/bootlog.txt", "a") as f:
        f.write("%d boot.py\n" % time.ticks_ms())
except Exception:
    pass
