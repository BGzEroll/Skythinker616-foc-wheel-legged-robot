"""回放 manual1 的 20 Hz 遥测，模拟录像中断及手动停机。无需连接实机。"""
import csv
import io
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

import stand_session
from stand_plan import encode

folder = Path(__file__).resolve().parents[3] / "仿真/matlab/输入/低姿态"
with (folder / "manual1_20Hz.csv").open() as f:
    rows = list(csv.reader(f))[1:]
plan = encode([0]*4, [0]*4, [0]*4, [856, 3454, 508, 3692], 1, 2800, 1, 2.25)


def replay(plan, manual_stop):
    stream = iter([b"REA", b"DY 853 3448 3609 506 3698 2642\r\n"] +
                  [("T " + " ".join(row) + "\r\n").encode() for row in rows] +
                  [b""] * 20 + [b"ST", b"OP 60928 1 1\r\n", b"FINISH\r\n"])
    tick = 0
    writes = []

    def read(size):
        nonlocal tick
        tick += 1
        return next(stream)

    port = SimpleNamespace(read=read, write=writes.append)
    trigger = SimpleNamespace(exists=lambda: True)
    stop = SimpleNamespace(exists=lambda: manual_stop and tick == len(rows) + 10)
    with patch.object(stand_session.time, "monotonic", lambda: tick * .05):
        result = stand_session.run(port, plan, trigger, stop, io.BytesIO(),
                                   camera_ready=lambda: tick < len(rows))
    assert result == (True, True)
    assert writes[0] == plan
    if manual_stop:
        assert writes[1:] == [b"K"] * (len(rows) + 7) + [b"S"]
    else:
        assert writes[1:] == [b"K"] * (len(rows) + 21)


if __name__ == "__main__":
    locked = encode([359, 209, 208, 174], [0]*4, [1.8]*4, [855, 3454, 509, 3690],
                    hold=1800, pitch=2.25, lock=True)
    assert locked[20:22] == bytes(2) and all(locked[16:20])
    assert int.from_bytes(locked[24:26], "little") == 4000
    assert int.from_bytes(plan[24:26], "little") == 100
    for packet in (plan, locked):
        replay(packet, False)
        replay(packet, True)
    print("PASS: manual1 视频中断不影响双轮及锁腿平衡心跳，手动停机只发送一次")
