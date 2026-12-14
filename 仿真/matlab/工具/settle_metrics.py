"""汇总双轮试验。相对位置基准为首个指令前 1.5 秒，末段另列长窗口。"""
import csv
from pathlib import Path
import numpy as np

base = Path(__file__).resolve().parents[1]


def intervals(t, target):
    changes = t[1:][np.diff(target) != 0]
    starts = np.rint(changes[np.r_[True, np.diff(changes) > 2]])
    return np.r_[starts, t[-1]+.02]


def metrics(root):
    t,x,p,q,wl,wr,u,target,l,r = np.loadtxt(root/'settle.csv', delimiter=',', skiprows=1).T
    vt,_,px,_,rim,_ = np.loadtxt(root/'camera.csv', delimiter=',', skiprows=1).T
    scale = np.nanmedian(rim)/27.5
    ends = intervals(t, target)
    x -= x[(t >= ends[0]-1.5) & (t < ends[0])].mean()
    cam = (px-np.nanmedian(px[(vt >= ends[0]-1.5) & (vt < ends[0])]))/scale
    for i,end in enumerate(ends):
        begin = ends[i-1] if i else 0
        for width in ([1.5, 20] if i and end-begin >= 25 else [1.5]):
            k = (t >= end-width) & (t < end)
            v = cam[(vt >= end-width) & (vt < end)]
            v = v[np.isfinite(v)]
            val = target[k][-1]
            # 从发令算起，按连续 200 ms 平均值检查此后是否始终留在 ±1 mm 内。
            w = x[(t >= begin) & (t < end)].reshape(-1,10).mean(axis=1)
            outside = np.flatnonzero(abs(w-val)>1)
            ts = (outside[-1]+1)*.2 if outside.size else 0
            if ts >= end-begin-.01 or not i:
                ts = float('nan')
            row = [end,width,val,x[k].mean(),x[k].std(),np.median(v),v.std(),np.ptp(v),
                   p[k].mean(),p[k].std(),np.mean(u[k]**2)**.5,np.mean(abs(l[k]-r[k]))*65*np.pi/4096,ts,len(v)]
            yield [root.name]+[f'{a:.4f}' for a in row]


if __name__ == '__main__':
    with (base/'结果/回稳/实测.csv').open('w', newline='') as f:
        out = csv.writer(f,lineterminator='\n')
        out.writerow('run,end_s,width_s,target_mm,encoder_mm,encoder_sd_mm,video_mm,video_sd_mm,video_pp_mm,pitch_deg,pitch_sd_deg,cmd_rms_rad_s,wheel_diff_mm,settle_1mm_s,frames'.split(','))
        for root in sorted((base/'输入/回稳').glob('lqi*')):
            out.writerows(metrics(root))
