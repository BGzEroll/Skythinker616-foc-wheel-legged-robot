"""本车 ESP32 RAM 平衡及关节 VMC 测试。各模式分别加载独立镜像。"""
import argparse
import csv
import hashlib
import json
import os
import re
from pathlib import Path
import signal
import subprocess
import sys
import time
import urllib.request

from stand_plan import encode
from stand_session import run

BENCH = Path(__file__).resolve().parent
IMAGE = BENCH / 'build-stand-once/probe.bin'
MANUAL = BENCH / 'build-stand-manual/probe.bin'
VMC_LQI = BENCH / 'build-stand-vmc-lqi/probe.bin'
RECOVER = BENCH / 'build-stand-recover/probe.bin'
VMC = BENCH / 'build-stand-vmc/probe.bin'
SETTLE = BENCH / 'build-stand-settle/probe.bin'
JOINTS = (1, 2, 4, 5)
RECOVERY_MODES = {'lift':1, 'balance':2, 'live':3, 'lift3':4, 'balance3':5, 'lift_front':6, 'balance_front':7, 'diagonal':8, 'park_only':9}
REASONS = {1:'主机停止', 2:'心跳超时', 3:'CAN 交换失败', 4:'驱动状态异常', 5:'关节速度或位移越界',
           6:'关节跟踪异常', 7:'关节偏离参考位置', 8:'姿态或时间对齐异常', 9:'轮速与姿态时间对齐失败', 10:'旧版后倒退出',
           11:'稳定窗口达标', 12:'达到本场半圈轮角边界', 13:'观察满 2 秒',14:'测试序列完成'}
opener = urllib.request.build_opener(urllib.request.ProxyHandler({}))


def board_diagnosis(serial, verify):
    def counters(log):
        result = {}
        for line in log.splitlines():
            if line.startswith('BOARD '):
                slot, ticks, pi = map(int, line.split()[1:])
                result[slot] = (ticks, pi)
        return result
    before, after = counters(serial), counters(verify)
    if not after:
        return []
    lines = ['- 复查时各板运行计数折算 ' + '，'.join(
        f'S{k} {ticks/20000:.2f} s' for k, (ticks, _) in sorted(after.items())) + '。']
    restarted = [k for k, (ticks, _) in after.items() if k in before and ticks < before[k][0]]
    if restarted:
        lines.append('- 运行计数回退的槽位 ' + '、'.join(map(str, sorted(restarted))) +
                     '。检查电机板复位和共用供电，计数器也可能回绕。')
    if 3 in after and 6 in after:
        lines.append(f'- 复查时左右轮速度环累计执行 {after[3][1]}、{after[6][1]} 次。')
    return lines


def report(out):
    rows = {k: [] for k in ['D','B','U','READY','WINDOW','STOP','OFF','TRIAL','V','STROKE','R','A','E','RETURNED','GAINS','F','PARK_END','PARKING','PARKED']}
    cycles=[]
    serial=(out/'capture.log').read_text(errors='replace')
    # 主机 GO 时间戳可能刚好插在两段串口数据之间，先拼回原始 IMU 行。
    def new_cycle():
        cycles.append({name:[] for name in ('BALANCING','UPRIGHT','PARKING','PARK_END','Y','F','V','STROKE','RETURNED')})
    new_cycle()
    for line in re.sub(r'\nGO [0-9.]+\n', '', serial).splitlines():
        cols = line.split()
        if not cols or line.startswith('E ('):
            continue
        name=cols[0]
        if name=='RESUMING':
            new_cycle()
        if name in rows or name in cycles[-1]:
            values=[int(x) for x in cols[1:]]
            if name in rows:
                rows[name].append(values)
            if name in cycles[-1]:
                cycles[-1][name].append(values)
    def last(key):
        return rows[key][-1] if rows[key] else []
    def save(file, header, data):
        with (out/file).open('w', newline='') as f:
            w = csv.writer(f)
            w.writerow(header.split())
            w.writerows(data)
    save('encoder.csv', 'us enabled valid v1 v2 v4 v5 s1 s2 s3 s4 s5 s6', rows['D'])
    save('imu.csv', 'tick pitch rate speed3 speed6 ref', rows['B'])
    save('pwm.csv', 'tick pwm3 pwm6', rows['U'])
    settle = 'STAND_SETTLE' in serial
    coupled = 'STAND_VMC_LQI' in serial
    continuous = 'STAND_MANUAL_REAR' in serial or settle or coupled
    plan = (out/'plan.bin').read_bytes() if (out/'plan.bin').exists() else b''
    target = int.from_bytes(plan[26:28], 'little', signed=True)
    wheels_only = continuous and plan and not any(plan[16:20])
    lines = ['# 仅双轮平衡' if wheels_only else '# 持续锁腿平衡' if continuous else '# 单次锁腿起立', '']
    ok = False
    if coupled:
        lines=['# VMC 与双轮 LQI 联合测试','']
    if rows['V']:
        save('vmc.csv','tick target_um left_um right_um q1_mv q2_mv q4_mv q5_mv pitch_cdeg',rows['V'])
    if 'RECOVER' in serial or (not serial and (out/'probe.bin').exists() and b'RECOVER\0' in (out/'probe.bin').read_bytes()):
        lines=['# 搭箱恢复与持续平衡试验','']
        save('recover.csv','tick pitch_cdeg rate_cdps s1 s2 s4 s5 speed3 speed6 ref enabled valid front rear',rows['R'])
        save('roll.csv','tick roll_cdeg',rows['A'])
        save('field.csv','tick amp1 amp2 amp4 amp5',rows['E'])
        if rows['F']:
            lines=['# 对角折腿起停','']
            def numbered(key):
                return ([i,*r] for i,c in enumerate(cycles,1) for r in c[key])
            save('park.csv','cycle tick pitch_cdeg roll_cdeg q1 q2 q4 q5 w3 w6 ref3 ref6 amp1 amp2 amp4 amp5 duty3 duty6',numbered('F'))
            save('heading.csv','cycle tick relative_yaw_cdeg',numbered('Y'))
            for i,c in enumerate(cycles,1):
                lines.append(f'第 {i} 轮')
                for tick,pitch,rate in c['BALANCING']:
                    lines.append(f'- {tick/500:.3f} 秒开始平衡纠偏，俯仰 {pitch/100:.2f}°。')
                for tick,pitch,roll in c['UPRIGHT']:
                    lines.append(f'- {tick/500:.3f} 秒转入双轮支撑，俯仰 {pitch/100:.2f}°，横滚 {roll/100:.2f}°。')
                if c['STROKE']:
                    from stroke import summarize
                    lines.extend(summarize(c))
                for begin,end in zip(c['PARKING'],c['PARK_END']):
                    lines.append(f'- 回位用时 {(end[0]-begin[0])/500:.3f} 秒。')
            lines.append(f'- 停车待命 {len(rows["PARKED"])} 次，接管 {serial.count("BALANCING ")} 次。')
        if rows['R']:
            pitch=[r[1]/100 for r in rows['R']]
            lines.append(f'- 俯仰从 {pitch[0]:.2f}° 到 {pitch[-1]:.2f}°，最高 {max(pitch):.2f}°。')
        transfer=next((s.split() for s in serial.splitlines() if s.startswith('BALANCING ')),None)
        if transfer and not rows["F"]:
            last_tick=max((int(s.split()[1]) for s in serial.splitlines() if s.startswith('T ')),default=int(transfer[1]))
            lines.append(f'- 第 {transfer[1]} 拍转入双轮 LQI，接管俯仰 {int(transfer[2])/100:.2f}°，遥测覆盖 {(last_tick-int(transfer[1]))/500:.2f} s。')
        if rows['STROKE'] and not rows['F']:
            from stroke import summarize
            lines.extend(summarize(rows))
        if last('STOP'):
            n,off,reason=last('STOP')[:3]
            disabled=off and last('OFF')==[0,15,0,48]
            lines.append(f'- 第 {n} 拍结束，{REASONS.get(reason,reason)}，六轴停机{"已回读" if disabled else "未确认"}。')
            ok=bool(disabled and (reason==14 or ((transfer or rows["PARK_END"]) and reason==1)))
        elif 'POSE' in serial:
            lines.append('起始关节角与该段轨迹不符，未执行。')
        elif 'GO ' not in serial:
            lines.append('未下发动作。')
        else:
            lines.append('未收到结束记录。')
    elif 'STAND_VMC' in serial and not coupled:
        lines=['# 关节 VMC 台架','']
        if last('STOP'):
            n,idle,code,*_=last('STOP')
            ok=bool(idle and code==0 and n==len(rows['D'])==1600 and last('OFF')==[0,15,0,48])
            lines.append(f'{"完成" if ok else "未完成"} {n} 拍，原因 {code}，OFF {last("OFF")}。')
            for start,end in ((0,60),(550,1050),(1500,1600)):
                end=min(n,end)
                samples=[r for r in rows['V'] if start<=r[0]<end]
                if samples:
                    values=[round(sum(r[j] for r in samples)/len(samples)) for j in range(1,8)]
                    lines.append(f'- {start}–{end-1} 拍，目标、左右腿增量 μm 和四路 q 指令 mV 为 {values}。')
    elif last('STOP') and last('WINDOW'):
        n, idle, code, *_ = last('STOP')
        first, end = last('WINDOW')
        stable, brake, *_ = last('TRIAL') or [0,-1]
        stop = brake+1 if brake>=0 else end
        data = [b for b in rows['B'] if first>=0 and first<=b[0]<stop]
        complete = (len(rows['D'])==len(rows['B'])==n and
                    all(b[0]==i for i,b in enumerate(rows['B'])))
        off = idle and last('OFF')==[0,15,0,48]
        ok = bool(off and complete and code==11 and stable>=250 and len(data)>=250
                  and data[0][1] <= -5000 and all(abs(b[1]-target)<=400 and abs(b[2])<=1500
                  and rows['D'][b[0]][1:3]==[63,63] for b in data[-250:]))
        result = '从后膝支撑起立并稳定' if ok else '未验证从后膝支撑稳定站起'
        if continuous:
            result = '手动停止' if code==1 else '持续运行中断'
            if coupled:
                start,plateau_end=6550,7050
                t0,duration=6000,1600
                if last('STROKE'):
                    mm,t0,ramp,duration=last('STROKE')
                    lines.append(f'下发行程 {mm} mm，预定伸缩序列 {duration/500:.2f} s。')
                    start=t0+150+ramp+100
                    plateau_end=start+300
                plateau=[v for v in rows['V'] if start<=v[0]<plateau_end]
                ok=bool(off and code==14 and len(plateau)==(plateau_end-start)//10)
                result='联合序列完成' if ok else '联合序列未完成'
                moving=[v for v in rows['V'] if t0<=v[0]<stop]
                if moving:
                    pitch=[v[8]/100 for v in moving]
                    lines.append(f'伸缩段俯仰 {min(pitch):.2f}° 至 {max(pitch):.2f}°。四路最大电压指令 {max(abs(q) for v in moving for q in v[4:8])/1000:.3f} V。')
                if ok:
                    rest=[v for v in moving if t0+duration-100<=v[0]<t0+duration]
                    if rest:
                        l,r=(sum(v[j] for v in rest)/len(rest)/1000 for j in (2,3))
                        lines.append(f'回收末段左右腿平均增量 {l:.3f}、{r:.3f} mm。')
                if plateau:
                    goal,left,right=(sum(v[j] for v in plateau)/len(plateau)/1000 for j in (1,2,3))
                    lines.append(f'伸长平台第 {start}–{plateau_end-1} 拍共 {len(plateau)} 个采样点，目标 {goal:.3f} mm，左右腿平均伸长估计 {left:.3f}、{right:.3f} mm。')
            if settle and code==14:
                result='小位移采集完成'
            lines.append(f'记录末尾 {len(rows["B"])} 拍，运行期间的低频遥测见 capture.log。')
        lines += [f'**{result}**。结束原因 {code}，{REASONS.get(code,"其他")}。', '',
                  f'- 结束当次六轴禁驱动回读{"通过" if off else "未确认"}，OFF {last("OFF")}。',
                  f'- 编码器与姿态记录 {len(rows["D"])} / {len(rows["B"])} 拍，共运行 {n} 拍。']
        if data:
            lines += [f'- LQR 第 {first}–{stop-1} 拍，已完成 {(stop-first)*2} ms。零速收尾 {max(0,end-stop)*2} ms。',
                      f'- 下列统计取已保存的第 {data[0][0]}–{data[-1][0]} 拍。',
                      f'- 俯仰起点 {data[0][1]/100:.2f}°，最大 {max(b[1] for b in data)/100:.2f}°，LQR 末拍 {data[-1][1]/100:.2f}°。',
                      f'- 角速度积分约 {sum(b[2] for b in data)*.00002:+.2f}°。',
                      f'- 轮速指令范围 {min(b[5] for b in data)/100:.2f} 至 {max(b[5] for b in data)/100:.2f} rad/s，满幅 {sum(abs(b[5])==4000 for b in data)*2} ms。',
                      '- 左右轮反馈速度绝对峰值分别为 '+'、'.join(f'{max(abs(b[j]) for b in data)/100:.2f}' for j in (3,4))+' rad/s。']
            if not continuous:
                lines.append(f'- 末段连续稳定 {stable*2} ms。')
            pwm = [u for u in rows['U'] if first<=u[0]<stop]
            if pwm:
                lines.append(f'- 两轮同时达到调制上限的反馈共 {sum(abs(l)==abs(r)==923 for _,l,r in pwm)} 拍。')
            if complete and first>0:
                d = rows['D']
                def delta(x,y):
                    return (x-y+2048)%4096-2048
                def travel(j,k):
                    return sum(delta(d[i][j],d[i-1][j]) for i in range(first,k))*360/4096
                lines += ['- 左右轮在 LQR 段的编码器净转角为 '+'、'.join(f'{travel(j,stop):+.1f}°' for j in (9,12))+'，不等同于地面位移。',
                          f'- 四关节相对起点最大偏差 {max(abs(delta(r[j],d[0][j])) for r in d[first:stop] for j in (7,8,10,11))*360/4096:.2f}°。']
                if wheels_only:
                    lines.append(f'- 驱动段四关节使能非零拍数 {sum(bool(r[1]&15) for r in d[first:stop])}。')
    else:
        lines.append('缺少 STOP 或 WINDOW，无法确认起立和停机。')
    for line in serial.splitlines():
        if 'TX timeout' in line:
            lines.append(f'- `{line}`')
    if (out/'verify.log').exists():
        verify=(out/'verify.log').read_text(errors='replace')
        verified='IDLE 0 15 0 48' in verify
        lines.append(f'- 复位后独立复查六轴使能位{"均关闭" if verified else "未确认"}。')
        lines.extend(board_diagnosis(serial, verify))
    if (out/'state.json').exists():
        state=json.loads((out/'state.json').read_text())
        lines += ['',f'参数恢复核对{state.get("restore","未确认")}。']
        if state.get('session') != [True,True]:
            lines.append('下发或日志回传未完成。')
        if 'post' in state:
            lines += [f'复位后零输出采样俯仰 {state["post"]["pitch_deg"]:.2f}°，横滚 {state["post"]["roll_deg"]:.2f}°。']
        if state.get('error'):
            lines.append(state['error'])
    text='\n'.join(lines)+'\n'
    (out/'report.md').write_text(text)
    print(text)
    return ok


def api(path, body=None):
    with opener.open('http://192.168.114.126/api/'+path, data=body, timeout=4) as resp:
        if body is None:
            return json.load(resp)
    for _ in range(70):
        time.sleep(.1)
        status=api('status')
        if not status['busy']:
            return status
    raise RuntimeError('主控忙')


def snapshot(out, name):
    p=api('params')
    (out/(name+'.json')).write_text(json.dumps(p,ensure_ascii=False,indent=2))
    return p['slots']


def load(station,out,packet=None,continuous=False,settle=False,vmc=False,short_cycle=False):
    sys.path.insert(0,str(station))
    import ch
    def ready():
        if continuous and not (settle or vmc):
            return b'STAND_MANUAL_REAR' in (out/'capture.log').read_bytes()
        cameras=[('video.csv',0)] if short_cycle else [('video.csv',0),('left/ts.csv',1)]
        for name,col in cameras:
            ts=float((out/name).read_text().splitlines()[-1].split()[col])
            if time.monotonic()-ts>=.6:
                return False
        marker=b'STAND_VMC_LQI' if vmc and continuous else b'STAND_VMC' if vmc else b'STAND_SETTLE' if settle else b'STAND_ONCE'
        lines=(out/'capture.log').read_bytes().splitlines()
        return marker in lines and (not short_cycle or b'IDLE 0 15 0 48' in lines)
    ch.read(.1)
    ch.reset(1)
    time.sleep(.12)
    port=ch.Port()
    try:
        esp=ch.ESP32ROM(port)
        esp.cache.update(usb_vid=0x1a86,usb_pid=0x7523)
        esp.connect(mode='no-reset',warnings=False)
        if bytes(esp.read_mac()).hex()!='30aea4efaadc':
            raise RuntimeError('非本车 ESP32')
        image = MANUAL if continuous else IMAGE
        ch.esptool.load_ram(esp,str(image if packet is None else out/'probe.bin'))
        if packet is None:
            # 只接收启动自检，不进入下发计划和心跳的会话。
            data=bytearray()
            port.timeout=.1
            end=time.monotonic()+4
            while time.monotonic()<end and b'READY' not in data:
                data.extend(port.read(4096))
            data.extend(f'\nHOST {time.monotonic()}\n'.encode())
            (out/'verify.log').write_bytes(data)
            print(data.decode(errors='replace'))
            return b'IDLE 0 15 0 48' in data
        with (out/'capture.log').open('wb',buffering=0) as log:
            return run(port,packet,out/'trigger',out/'STOP',log,ready,continuous=continuous,short_cycle=short_cycle)
    finally:
        try:
            port.close()
        finally:
            ch.reset(0)
            ch.d.lease.close()
            ch.d.s.close()


def wait_hub():
    for _ in range(30):
        time.sleep(.4)
        try:
            s=api('status')
            if not s['busy'] and len(s['devices'])==6:
                return
        except OSError:
            continue
    raise RuntimeError('主控或六板未恢复')


def trial(station,out,video_python,continuous=False,wheels_only=False,settle=False,vmc=False,stroke=6,recovery=None,short_cycle=False):
    if recovery:
        path,marker=RECOVER,b'RECOVER\0'
    elif vmc:
        path,marker=(VMC_LQI,b'STAND_VMC_LQI\0') if continuous else (VMC,b'STAND_VMC\0')
    elif settle:
        path,marker=SETTLE,b'STAND_SETTLE\0'
    else:
        path,marker=(MANUAL,b'STAND_MANUAL_REAR\0') if continuous else (IMAGE,b'STAND_ONCE\0')
    image=path.read_bytes()
    if marker not in image or (not recovery and b'RECOVER\0' in image):
        raise RuntimeError('RAM 镜像与请求模式不符')
    out.mkdir(parents=True)
    if recovery=='diagonal':
        (out/'diagonal').touch()
    print('记录目录', out)
    def stop(signum, frame):
        normal=out/'SHUTDOWN'
        (normal if recovery=='diagonal' and signum==signal.SIGINT and not normal.exists() else out/'STOP').touch()
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig,stop)
    (out/'capture.log').touch()
    if vmc and continuous:
        if recovery:
            stroke=RECOVERY_MODES[recovery]
        voltages=[3.15,6.69,3.15,3.15] if recovery=='balance' else [4.8]*4
        packet=encode([359,209,208,174],[0]*4,voltages,[855,3454,509,3690],
                      move=stroke,hold=1800,speed_limit=40,vmc_lqi=True)
    elif vmc:
        packet=encode([359,209,208,174],[0]*4,[3.3]*4,[855,3454,509,3690],move=300,hold=300)
    elif wheels_only:
        packet=encode([0]*4,[0]*4,[0]*4,[855,3454,509,3690],move=1,hold=1800,speed_limit=40)
    else:
        packet=encode([359,209,208,174],[0]*4,[1.8]*4,[855,3454,509,3690],hold=1800,lock=True)
    (out/'plan.bin').write_bytes(packet)
    (out/'probe.bin').write_bytes(image)
    state={'sha256':hashlib.sha256(image).hexdigest()}
    recording=[]
    original=None
    try:
        status=api('status')
        if status['busy'] or sorted((d['slot'],d['version']) for d in status['devices'])!=[(i,1217) for i in range(1,7)]:
            raise RuntimeError('六板未就绪')
        before=snapshot(out,'before')
        if not all(s['synced'] and s['active']==s['saved'] for s in before):
            raise RuntimeError('存在未同步或临时参数')
        original=before
        field_limit=892 if recovery in ('balance','balance3','balance_front','diagonal','park_only','live') else 640 if vmc and continuous else 460
        for j in JOINTS:
            api(f'params/apply?slot={j}',b'{"sf":0}' if wheels_only else json.dumps(dict(sf=0,pwm_limit=field_limit)).encode())
        active=snapshot(out,'active')
        if not all(s['synced'] and (s['active']['sf']==0 and (wheels_only or s['active']['pwm_limit']==field_limit) if s['slot'] in JOINTS
                   else s['lqrMatch'] and s['active']['mechanical_dir']==1 and s['active']['speed_centi']==4000) for s in active):
            raise RuntimeError('测试参数不匹配')
        env=dict(os.environ,OUT=str(out),T=str(out),CAM='http://develop.home.arpa:18086/api')
        cameras=[] if continuous and not (settle or vmc) else ['camlogfast','csidefast']
        if short_cycle:
            cameras=['camlogfast']
        for script in cameras:
            with (out/(script+'.log')).open('wb') as f:
                recording.append(subprocess.Popen([video_python,str(station/(script+'.py'))],env=env,stdout=f,stderr=f))
        (out/'trigger').touch()
        state['session']=load(station,out,packet,continuous,settle,vmc,short_cycle)
    except Exception as e:
        state['error']=str(e)
        raise
    finally:
        (out/'done').touch()
        try:
            if original:
                wait_hub()
                capture=(out/'capture.log').read_bytes()
                if b'GO ' in capture and b'OFF 0 15 0 48' not in capture:
                    sys.modules.pop('ch',None)
                    load(station,out,continuous=continuous)
                    wait_hub()
                for s in api('params')['slots']:
                    if s['slot'] in JOINTS and s['active']!=s['saved']:
                        api('params/restore?slot='+str(s['slot']),b'')
                state['restore']='通过' if snapshot(out,'after')==original else '不一致'
                s=api('sample',b'')
                (out/'post.json').write_text(json.dumps(s,ensure_ascii=False,indent=2))
                if s['cycles']==1000 and s['balance']['samples']:
                    state['post']=s['balance']
        finally:
            (out/'state.json').write_text(json.dumps(state,ensure_ascii=False,indent=2))
            report(out)
            for process in recording:
                process.wait(timeout=8)


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    action=parser.add_mutually_exclusive_group(required=True)
    action.add_argument('--report',type=Path)
    action.add_argument('--verify-off',type=Path,help='只加载并读取禁驱动自检，不发送任何计划')
    action.add_argument('--run',type=Path,help='创建本次记录目录，自动执行一次')
    action.add_argument('--continuous',type=Path,help='启动持续锁腿平衡，按 Ctrl+C 停止')
    action.add_argument('--wheels-only',type=Path,help='仅驱动双轮，四关节关闭')
    action.add_argument('--vmc-lqi',type=Path,help='双轮平衡期间小幅 VMC 伸缩')
    action.add_argument('--recover-lift',dest='lift',type=Path,help='从后膝着地姿态搭箱，结束后释放')
    action.add_argument('--lift3',type=Path,help='从后膝着地姿态差速对中，S3 侧搭箱')
    action.add_argument('--balance3',type=Path,help='S3 侧支撑时收回 S4 与 S5，再持续平衡')
    action.add_argument('--lift-front',type=Path,help='前膝着地，S3 侧搭箱')
    action.add_argument('--balance-front',type=Path,help='前膝已搭箱，收腿并接入持续平衡')
    action.add_argument('--park-only',type=Path,help='低位折至对角停车姿态')
    action.add_argument('--low-cycle',type=Path,help='俯视录像，低位起立后自动折腿停车一次')
    action.add_argument('--diagonal',type=Path,help='从对角折腿姿态起立并持续平衡')
    action.add_argument('--live-vmc',dest='live',type=Path,help='低姿态进入持续平衡，运行中可多次下发 VMC 行程')
    action.add_argument('--recover-balance',dest='balance',type=Path,help='从已搭箱姿态收腿并接入持续 LQI')
    action.add_argument('--vmc',type=Path,help='仅四关节虚拟弹簧伸缩，两轮禁驱动')
    action.add_argument('--settle',type=Path,help='双轮小位移回稳试验，双机位同步记录')
    parser.add_argument('--stroke',type=int,default=6,help='联合伸缩行程 mm（2–75）')
    parser.add_argument('--station',type=Path,help='本机 USB/IP 和两路录像适配脚本所在目录')
    parser.add_argument('--video-python',default=sys.executable)
    args=parser.parse_args()
    if not 2<=args.stroke<=75:
        parser.error('伸缩行程须为 2–75 mm')
    if args.report:
        report(args.report)
    elif args.verify_off and args.station:
        verified=load(args.station.resolve(),args.verify_off.resolve())
        wait_hub()
        report(args.verify_off)
        sys.exit(0 if verified else 1)
    elif args.station:
        recovery=next((k for k in RECOVERY_MODES if getattr(args,k)),None)
        out=getattr(args,recovery) if recovery else (args.vmc_lqi or args.vmc or args.settle
                                                     or args.wheels_only or args.continuous or args.run)
        if args.low_cycle:
            recovery,out='diagonal',args.low_cycle
        trial(args.station.resolve(),out.resolve(),args.video_python,recovery=recovery,short_cycle=bool(args.low_cycle),
              stroke=args.stroke,continuous=not (args.run or args.vmc),vmc=bool(recovery or args.vmc or args.vmc_lqi),
              wheels_only=bool(args.wheels_only or args.settle),settle=bool(args.settle))
    else:
        parser.error('实机操作需要 --station')
