"""在现有 RECOVER 平衡会话中下发单次 VMC 往返，单位 mm。"""
import argparse
from pathlib import Path
import struct
import zlib
import time
import fcntl


def encode(mm, ramp=None, hold=500, voltage=5.88, kp=130, kd=105, swing=145, damping=100, support=120, ki=200):
    if ramp is None:
        ramp=281+30*mm
    if not 2<=mm<=75 or ramp<250 or not 0<voltage<=6.69 or not kp:
        raise ValueError('行程 2–75 mm，单程至少 250 拍，电压 0–6.69 V，刚度为正')
    b=struct.pack('<HH8B',ramp,hold,mm,round(voltage/.03),kp,kd,swing,damping,support,ki)
    return b+struct.pack('<I',zlib.crc32(b))


def submit(out,packet):
    path=out/'stroke.bin'
    if path.exists():
        raise RuntimeError('上一次指令尚未发送')
    tmp=path.with_suffix('.tmp')
    tmp.write_bytes(packet)
    tmp.replace(path)


def complete_line(log):
    """串口分块落盘。保留半行，在下次读时补齐回执。"""
    pos=log.tell()
    line=log.readline()
    if line and not line.endswith(b'\n'):
        log.seek(pos)
        return b''
    return line


def summarize(rows):
    """以固件拍号分段，区分轨迹结束和实际到位。"""
    for mm,start,ramp,duration in rows['STROKE']:
        end=start+duration
        run=[v for v in rows['V'] if start<=v[0]<end]
        complete=[end] in rows['RETURNED']
        state='往返结束' if complete else '未完成'
        yield f'- 第 {start} 拍，目标 {mm} mm，{state}。'
        if not run:
            continue
        def pair(segment,fn):
            return ' / '.join(f'{fn([v[k] for v in segment])/1000:.2f}' for k in (2,3))
        def mean(x):
            return sum(x)/len(x)
        yield f'  两侧峰值 {pair(run,max)} mm，最大左右差 {max(abs(v[2]-v[3]) for v in run)/1000:.2f} mm。'
        plateau=[v for v in run if start+ramp+250<=v[0]<end-ramp-250]
        if plateau:
            yield f'  平台均值 {pair(plateau,mean)} mm。'
        if complete:
            tail=[v for v in run if v[0]>=end-100]
            if tail:
                yield f'  最后 0.2 秒均值 {pair(tail,mean)} mm。'


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('out',type=Path,help='运行中的记录目录')
    parser.add_argument('mm',type=int,nargs='+',help='依次执行各行程，回到低位后才发下一条')
    parser.add_argument('--ramp',type=int,help='单程时间，单位 2 ms')
    parser.add_argument('--hold',type=int,default=500,help='额外保持，单位 2 ms，另有 500 拍平台稳定时间')
    parser.add_argument('--voltage',type=float,default=5.88,help='关节幅值上限，单位 V')
    for key in ['kp','kd','swing','damping','support','ki']:
        parser.add_argument('--'+key,type=int,default=argparse.SUPPRESS,help='基准值的百分比')
    args=vars(parser.parse_args())
    out=args.pop('out')
    strokes=args.pop('mm')
    packets=[encode(mm,**args) for mm in strokes]
    with (out/'capture.log').open('rb') as log:
        fcntl.flock(log,fcntl.LOCK_EX|fcntl.LOCK_NB)
        if b'RECOVER' not in log.read(80) or (out/'state.json').exists():
            raise SystemExit('请指定运行中的在线 VMC 会话')
        log.seek(0,2)
        for mm,packet in zip(strokes,packets):
            submit(out,packet)
            ramp,hold=struct.unpack_from('<HH',packet)
            start=time.monotonic()
            while True:
                line=complete_line(log)
                if line.startswith(b'RETURNED '):
                    print(mm,'mm 往返结束',flush=True)
                    break
                if line.startswith((b'DECLINED',b'STOP ',b'OFF ',b'FINISH')) or (out/'STOP').exists():
                    raise SystemExit('会话拒绝或已退出')
                if not line:
                    if (out/'state.json').exists() or time.monotonic()-start>10+(2*ramp+hold)/500:
                        (out/'stroke.bin').unlink(missing_ok=True)
                        raise SystemExit('未收到往返结束记录，请查看 capture.log')
                    time.sleep(.05)
