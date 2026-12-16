"""ESP32 主控单轮架空实验。按 Ctrl+C 请求停机。"""
import argparse
import csv
import json
from pathlib import Path
import time
import urllib.request


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("hub", help="主控地址，如 http://192.168.1.20")
    parser.add_argument("slot", choices=["3", "6"])
    parser.add_argument("mode", choices=["sweep", "cruise", "bus"])
    parser.add_argument("folder", type=Path, help="创建新目录，保存本次实验")
    parser.add_argument("--lifted", required=True, action="store_true", help="确认轮胎悬空且线束已固定")
    args = parser.parse_args()
    client = urllib.request.build_opener(urllib.request.ProxyHandler({}))

    def request(path, post=False):
        url = args.hub.rstrip("/") + "/api/" + path
        req = urllib.request.Request(url, data=b"" if post else None, headers={"X-Bench": "lifted"})
        with client.open(req, timeout=5) as response:
            return response.read()

    args.folder.mkdir(parents=True)
    params = request("params")
    wheel = json.loads(params)["slots"][int(args.slot)-1]
    if not wheel["synced"] or not wheel["active"]["direction"]:
        raise SystemExit("轮板未同步或未标定")
    (args.folder / "motors.json").write_bytes(params)
    print("启动", wheel["uid"], args.mode, flush=True)
    request(f"experiment?slot={args.slot}&mode={args.mode}", True)
    try:
        while True:
            time.sleep(.12)
            request("experiment/heartbeat", True)
            status = request("status")
            if not json.loads(status)["busy"]:
                break
    finally:
        request("stop", True)
    (args.folder / "status.json").write_bytes(status)
    result = json.loads(status)
    test = result["test"]
    print(result["message"], test["rows"], "条，确认驱动关闭", bool(test["stopped"]))
    if test["rows"]:
        data = request("experiment/data")
        (args.folder / "wheel.csv").write_bytes(data)
    if test["dma"]:
        raw = request("experiment/dma")
        (args.folder / "dma.csv").write_bytes(raw)
        if test["dma"] != 768 or len(raw.splitlines()) != 769:
            raise SystemExit("DMA 记录不完整")
    else:
        version = next(d["version"] for d in result["devices"] if d["uid"] == wheel["uid"])
        if version < 1216 or test["stats"][1][5][1]:
            raise SystemExit("缺少 DMA 记录")
        print("未启用逐样本记录，保留 500 Hz 反馈")
    if not test["stopped"] or test["rows"] != 3500:
        raise SystemExit("实验未完成")
    rows = list(csv.DictReader(data.decode().splitlines()))
    if len(rows) != 3500 or any(int(r["status"]) != 129 for r in rows[3:]):
        raise SystemExit("检查反馈或下载完整性")
    print("平均 %.2f Hz，最长应答 %d μs" %
          (3499e6 / int(rows[-1]["us"]), max(int(r["reply_us"]) for r in rows)))


if __name__ == "__main__":
    main()
