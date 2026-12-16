"""支架 RAM 程序的串口会话。由加载器提供串口和手动触发、停机文件。"""
import re
import time


def run(port, packet, trigger, stop, log, camera_ready, *, continuous=False, short_cycle=False):
    joints = any(packet[16:20])
    wheels = any(packet[24:26])
    lock = wheels and packet[20:22] == b'\0\0'
    ready = sent = stopped = False
    diagonal = packet[20:22] == b'\x08\x00' and continuous and joints
    parking = parked = False
    balancing = False
    recovery = False
    tail = b""
    port.timeout = .045
    deadline = time.monotonic() + 190
    while time.monotonic() < deadline:
        chunk = port.read(4096)
        log.write(chunk)
        incoming = tail + chunk
        tail = incoming[-64:]
        if b'RECOVER' in incoming:
            recovery = True
        if b'FINISH' in incoming:
            return sent, True
        if b'STOP ' in incoming and not stopped:
            stopped = True
            deadline = time.monotonic() + 90
        now = time.monotonic()
        if not sent:
            ready = ready or re.search(rb'READY( [0-9]+){6}\r?\n', incoming) is not None
            if ready and trigger.exists():
                if stop.exists() or (diagonal and (trigger.parent/'SHUTDOWN').exists()) or ((joints or wheels) and not camera_ready()):
                    return False, False
                log.write(f'\nGO {now}\n'.encode())
                port.write(packet)
                if continuous:
                    print('已下发台架恢复计划。' if recovery else '已下发持续锁腿计划。' if lock else '已下发双轮平衡与 VMC 伸缩计划。' if joints else '已下发仅双轮计划，四关节关闭。', flush=True)
                sent = True
                started = heartbeat = now
                deadline = now + 90
        elif not stopped:
            if parking and not parked and b'PARKED ' in incoming:
                parked = True
                (trigger.parent/'PARKED').touch()
                print('已折腿，六轴关闭，等待再次启动。', flush=True)
            if not balancing and b'BALANCING ' in incoming:
                balancing = True
                record_until = now + 60
                print('台架恢复动作已切换到双轮 LQI。', flush=True)
            if balancing and now >= record_until:
                (trigger.parent/'done').touch()
                record_until = float('inf')
            if b'\nT ' in incoming and chunk:
                deadline = float('inf') if continuous else now + 90
            shutdown = diagonal and ((trigger.parent/'SHUTDOWN').exists() or
                                     (short_cycle and now-started>=6.5))
            if now - heartbeat >= .045:
                # 持续平衡只依赖板上反馈，录像中断不参与运行中的停机判断。
                expired = short_cycle and now-started>=12
                if stop.exists() or expired or (shutdown and parked) or (joints and not lock and not balancing and not camera_ready()):
                    port.write(b'S')
                    log.write(b'STOP_REQUEST\n')
                    stopped = True
                    deadline = now + 90
                else:
                    if parked and not short_cycle and (trigger.parent/'RESUME').exists():
                        (trigger.parent/'RESUME').unlink()
                        (trigger.parent/'PARKED').unlink()
                        print('收到再次起立请求。', flush=True)
                        port.write(b'G')
                        parking = parked = False
                    elif diagonal and not parking:
                        hold = trigger.parent/'PARK'
                        if shutdown or (not short_cycle and hold.exists()):
                            hold.unlink(missing_ok=True)
                            port.write(b'P' if shutdown else b'H')
                            parking = True
                    if balancing and not parking and not short_cycle:
                        for name, values, base in (('filter_ms', range(0, 9, 2), b'0'),
                                                   ('integral_pct', range(50, 151, 25), b'a')):
                            entry = trigger.parent/name
                            if entry.exists():
                                value = entry.read_text().strip()
                                entry.unlink()
                                if value.isdecimal() and int(value) in values:
                                    port.write(bytes([base[0]+values.index(int(value))]))
                        path=trigger.parent/'stroke.bin'
                        if path.exists():
                            packet=path.read_bytes()
                            path.unlink()
                            if len(packet)==16:
                                port.write(b'V'+packet)
                    port.write(b'K')
                    heartbeat = now
    return sent, False
