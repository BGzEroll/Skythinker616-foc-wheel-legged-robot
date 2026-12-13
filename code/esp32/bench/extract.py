"""从 ESP32 停机回放提取单轮完整记录。"""
import argparse
import csv
import re
import sys

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("--dma", action="store_true", help="导出连续 768 次 DMA 记录")
args = parser.parse_args()
log = sys.stdin.buffer.read().decode(errors="replace").replace("\r", "")
# 早期程序在停机回放时偶尔将看门狗诊断插入数据行。
log = re.sub(r"E \(\d+\) task_wdt: Task watchdog.*?Backtrace:[^\n]*\n\n", "", log, flags=re.S)
rows = [list(map(int, line.split()[1:])) for line in log.splitlines() if line.startswith("D ")]
if "STOP 3500 1 " not in log or "FINISH" not in log or len(rows) != 3500:
    sys.exit("未取得完整记录或停机应答")
enabled = 129 if "STOP 3500 1 1\n" in log else 179
if any(len(row) != 8 for row in rows) or any(row[6] != enabled for row in rows[1:]):
    sys.exit("记录损坏或驱动状态异常")
out = csv.writer(sys.stdout, lineterminator="\n")
if args.dma:
    trace = [list(map(int, line.split()[1:])) for line in log.splitlines() if line.startswith("R ")]
    if len(trace) != 768 or any(len(row) != 4 for row in trace):
        sys.exit("逐次 DMA 记录不完整")
    out.writerow(["dt_cycles", "angle", "rate_q11", "mechanical_u16"])
    out.writerows(trace)
    sys.exit()
out.writerow(["us", "ref_centi", "angle", "speed_centi", "integral_centi", "duty", "status", "reply_us"])
out.writerows(rows)
