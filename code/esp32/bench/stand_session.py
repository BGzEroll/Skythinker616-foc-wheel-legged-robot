"""支架 RAM 程序的串口会话。由加载器提供串口和手动触发、停机文件。"""
import re
import time


def run(port, packet, trigger, stop, log, camera_ready):
    joints = any(packet[16:20])
    wheels = any(packet[24:26])
    lock = wheels and packet[20:22] == b'\0\0'
    ready = sent = stopped = False
    tail = b""
    port.timeout = .045
    deadline = time.monotonic() + 190
    while time.monotonic() < deadline:
        chunk = port.read(4096)
        log.write(chunk)
        incoming = tail + chunk
        tail = incoming[-64:]
        if b'FINISH' in incoming:
            return sent, True
        if b'STOP ' in incoming:
            stopped = True
        now = time.monotonic()
        if not sent:
            ready = ready or re.search(rb'READY( [0-9]+){6}\r?\n', incoming) is not None
            if ready and trigger.exists():
                if stop.exists() or ((joints or wheels) and not camera_ready()):
                    return False, False
                log.write(f'GO {now}\n'.encode())
                port.write(packet)
                sent = True
                heartbeat = now
                deadline = now + 90
        elif not stopped:
            if b'\nT ' in incoming and chunk:
                deadline = now + 90
            if now - heartbeat >= .045:
                # 持续平衡只依赖板上反馈，录像中断不参与运行中的停机判断。
                if stop.exists() or (joints and not lock and not camera_ready()):
                    port.write(b'S')
                    log.write(b'STOP_REQUEST\n')
                    stopped = True
                else:
                    port.write(b'K')
                    heartbeat = now
    return sent, False
