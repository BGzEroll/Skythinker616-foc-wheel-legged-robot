"""回放 manual1 的 20 Hz 遥测，模拟录像中断及手动停机。无需连接实机。"""
import csv
import io
import tempfile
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


def replay_recovery():
    path = folder.parent / "倒地恢复/rise33/capture.log"
    stream = iter(path.read_bytes().splitlines(keepends=True))
    writes = []
    tick = 0
    import stroke
    partial=io.BytesIO(b"RETUR")
    assert not stroke.complete_line(partial) and partial.tell()==0
    partial.seek(0,2)
    partial.write(b"NED 169067\r\n")
    partial.seek(0)
    assert stroke.complete_line(partial)==b"RETURNED 169067\r\n"
    request=stroke.encode(75)
    assert int.from_bytes(request[:2],"little")==2531
    def read(size):
        nonlocal tick
        line = next(stream)
        if line.startswith(b"T "):
            tick = int(line.split()[1])
            if tick==10000:
                stroke.submit(Path(tmp),request)
                (Path(tmp)/"filter_ms").write_text("8")
                (Path(tmp)/"integral_pct").write_text("75")
        return line
    packet = encode([359,209,208,174], [0]*4, [3.15,6.69,3.15,3.15],
                    [855,3454,509,3690], move=2, hold=1800, speed_limit=40, vmc_lqi=True)
    port = SimpleNamespace(read=read, write=writes.append)
    with tempfile.TemporaryDirectory() as tmp, patch.object(stand_session.time, "monotonic", lambda: tick / 500):
        trigger = Path(tmp)/"trigger"
        trigger.touch()
        stop = SimpleNamespace(exists=lambda: tick >= 50000)
        finish = iter([b"STOP 50000 1 1\n", b"FINISH\n"])
        port.read = lambda size: next(finish) if b"S" in writes else read(size)
        assert stand_session.run(port, packet, trigger, stop, io.BytesIO(),
                                 camera_ready=lambda: tick < 3000, continuous=True) == (True, True)
        assert (Path(tmp)/"done").exists() and tick >= 50000
        assert writes.count(b"4")==writes.count(b"b")==1
        assert writes.count(b"V"+request)==1 and not (Path(tmp)/"stroke.bin").exists()
        assert writes[0] == packet and writes.count(b"S") == 1 and writes[-1] == b"S"


def replay_parking():
    packet = encode([359,209,208,174], [0]*4, [4.8]*4, [855,3454,509,3690],
                    move=8, hold=1800, speed_limit=40, vmc_lqi=True)
    writes = []
    with tempfile.TemporaryDirectory() as tmp:
        out = Path(tmp)
        trigger = out/'trigger'
        trigger.touch()
        def stream():
            yield b"RECOVER\nREADY 1852 1051 0 2175 517 0\n"
            yield b"BALANCING 592 375 7\n"
            (out/'PARK').touch()
            yield b"T 1800 400 0 0 0 0 0\n"
            assert writes[-2:] == [b'H',b'K']
            yield b"PARK_END 3340\nOFF 0 15 0 48\nPAR"
            yield b"KED 3340 1852 1051 0 2175 517 0\n"
            assert (out/'PARKED').exists()
            (out/'RESUME').touch()
            yield b""
            assert writes[-2:] == [b'G',b'K'] and not (out/'PARKED').exists()
            yield b"RESUMING\nBALANCING 592 390 7\n"
            (out/'SHUTDOWN').touch()
            yield b"T 2500 400 0 0 0 0 0\n"
            assert writes[-2:] == [b'P',b'K']
            yield b"PARK_END 4040\nOFF 0 15 0 48\nSTOP 4040 1 1\nFINISH\n"
        frames=stream()
        port=SimpleNamespace(read=lambda n: next(frames),write=writes.append)
        with patch.object(stand_session.time, 'monotonic', side_effect=(i*.06 for i in range(100))):
            assert stand_session.run(port,packet,trigger,out/'STOP',io.BytesIO(),
                                     camera_ready=lambda: True,continuous=True)==(True,True)
        assert [v for v in writes if v!=b'K']==[packet,b'H',b'G',b'P']


def replay_low_cycle():
    packet = encode([359,209,208,174], [0]*4, [4.8]*4, [855,3454,509,3690],
                    move=8, hold=1800, speed_limit=40, vmc_lqi=True)
    with tempfile.TemporaryDirectory() as tmp:
        out = Path(tmp)
        (out/'trigger').touch()
        (out/'PARK').touch()
        writes = []
        def stream():
            yield b"RECOVER\nREADY 1793 1076 2919 2155 571 113\n"
            yield b"BALANCING 592 280 -1043\n"
            assert b'P' not in writes
            yield b"T 3250 450 0 0 0 0 0\n"
            assert writes[-2:]==[b'P',b'K']
            yield b""
            assert writes[-1]==b'S'
            yield b"OFF 0 15 0 48\nSTOP 6000 1 1\nFINISH\n"
        frames = stream()
        port = SimpleNamespace(read=lambda n: next(frames), write=writes.append)
        with patch.object(stand_session.time, 'monotonic', side_effect=[0,0,0,1,1.2,6,6.5,11,12,13]):
            assert stand_session.run(port, packet, out/'trigger', out/'STOP', io.BytesIO(),
                                     camera_ready=lambda: True, continuous=True, short_cycle=True)==(True,True)
        assert [v for v in writes if v!=b'K']==[packet,b'P',b'S']


if __name__ == "__main__":
    locked = encode([359, 209, 208, 174], [0]*4, [1.8]*4, [855, 3454, 509, 3690],
                    hold=1800, pitch=2.25, lock=True)
    assert locked[20:22] == bytes(2) and all(locked[16:20])
    assert int.from_bytes(locked[24:26], "little") == 4000
    assert int.from_bytes(plan[24:26], "little") == 100
    for packet in (plan, locked):
        replay(packet, False)
        replay(packet, True)
    replay_recovery()
    replay_parking()
    replay_low_cycle()
    print("PASS: manual1 视频中断不影响双轮及锁腿平衡心跳，手动停机只发送一次")
