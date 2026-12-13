"""从 ESP32 停机回放提取单轮完整记录。"""
import csv
import re
import sys

log = sys.stdin.buffer.read().decode(errors="replace").replace("\r", "")
# 早期程序在停机回放时偶尔将看门狗诊断插入数据行。
log = re.sub(r"E \(\d+\) task_wdt: Task watchdog.*?Backtrace:[^\n]*\n\n", "", log, flags=re.S)
rows = [list(map(int, line.split()[1:])) for line in log.splitlines() if line.startswith("D ")]
if "STOP 3500 1 " not in log or "FINISH" not in log or len(rows) != 3500:
    sys.exit("未取得完整记录或停机应答")
if any(len(row) != 8 for row in rows) or any(row[6] & 0xa0 != 0xa0 for row in rows[1:]):
    sys.exit("记录损坏或驱动状态异常")
out = csv.writer(sys.stdout, lineterminator="\n")
out.writerow(["us", "ref_centi", "angle", "speed_centi", "integral_centi", "duty", "status", "reply_us"])
out.writerows(rows)
