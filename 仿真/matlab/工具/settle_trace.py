"""低姿态小位移试验。X 行 50 Hz，倒装侧相机拍摄的白轮毂内外边缘拟合。"""
from pathlib import Path
import argparse
import numpy as np
from settle_metrics import intervals

def read(root):
    lines = (root/'capture.log').read_text(errors='replace').splitlines()
    go = next(float(s.split()[1]) for s in lines if s.startswith('GO '))
    data = np.array([s.split()[1:] for s in lines if s.startswith('X ')],float)
    t,l,r,angle,rate,wl,wr,ref,target = data.T
    # 相对车架的编码器增量需加上车架转角。轮胎滑动、五连杆运动另用视频核验。
    pitch = angle/100
    x = 32.5*((l+r)*np.pi/4096 + np.deg2rad(pitch-pitch[0]))
    series = np.stack([t/500, x, pitch,rate/100,wl/100,wr/100,ref/100,target/100,l,r],axis=1)
    np.savetxt(root/'settle.csv',series,delimiter=',',fmt='%.6f',comments='',
               header='s,mm,pitch_deg,dps,left_rad_s,right_rad_s,cmd_rad_s,target_mm,left_counts,right_counts')
    return go,series

def rim(g):
    import cv2
    g=cv2.GaussianBlur(g,(5,5),1.2)
    circles=cv2.HoughCircles(g,cv2.HOUGH_GRADIENT,1,90,param1=100,param2=42,minRadius=60,maxRadius=112)
    if circles is None:return np.full(4,np.nan)
    x,y,_=min(circles[0],key=lambda c:abs(c[1]-155))
    # 沿轮缘法线找白色圆盘到黑橡胶之间的负梯度峰，迭代拟合圆心。
    u=np.arange(180)*np.pi/90
    a,b=np.cos(u),np.sin(u)
    r=np.arange(58,101,.25,dtype=np.float32)
    for _ in range(3):
        z=cv2.remap(g,(x+a[:,None]*r).astype('f'),(y+b[:,None]*r).astype('f'),cv2.INTER_LINEAR)
        v=z[:,:-6].astype(float)-z[:,6:]
        rr=r[v.argmax(1)]+.75
        keep=(abs(rr-np.median(rr))<3)&(v.max(1)>35)
        if keep.sum()<75:return np.full(4,np.nan)
        dx,dy,R=np.linalg.lstsq(np.stack([a,b,np.ones_like(a)],1)[keep],rr[keep],rcond=None)[0]
        x+=dx;y+=dy
    return [x+585,y+360,R,keep.sum()]

def camera(root,go,duration):
    import cv2
    ts=np.loadtxt(root/'left/ts.csv')
    table=[]
    for i,s in ts:
        if s-go<-.8 or s-go>duration+.25:continue
        im=cv2.imread(str(root/f'left/{int(i)}.jpg'),cv2.IMREAD_GRAYSCALE)
        if im is None:continue
        g=cv2.flip(im,-1)[360:688,585:1180]
        table.append([s-go,int(i),*rim(g)])
    table=np.array(table)
    np.savetxt(root/'camera.csv',table,delimiter=',',fmt='%.5f',comments='',
               header='s,frame,x_px,y_px,rim_px,inliers')
    return table

def summary(data,video):
    t,x,pitch,rate,wl,wr,ref,target,*_=data.T
    print('end_s command encoder_mm sd_mm pitch_deg sd_deg dps_sd cmd_rms wheel_sd camera_px camera_mm sd_mm')
    ends=intervals(t,target)
    for end in ends:
        k=(t>=end-1.5)&(t<end)
        if not k.any():continue
        if end==ends[0]:x0=x[k].mean()
        row=[end,target[k][-1],x[k].mean()-x0,x[k].std(),pitch[k].mean(),pitch[k].std(),rate[k].std(),
             np.mean(ref[k]**2)**.5,((wl[k]+wr[k])/2).std()]
        if video is not None:
            v=video[(video[:,0]>=end-1.5)&(video[:,0]<end),2]
            scale=np.nanmedian(video[:,4])/27.5  # 白轮毂直径约55 mm，按同帧轮胎外径折算
            if end==ends[0]:v0=np.nanmedian(v)
            row += [np.nanmedian(v),(np.nanmedian(v)-v0)/scale,np.nanstd(v)/scale]
        print(' '.join('%.3f'%z for z in row))

if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('directory',type=Path)
    parser.add_argument('--camera',action='store_true')
    args=parser.parse_args()
    root=args.directory
    go,data=read(root)
    video=camera(root,go,data[-1,0]) if args.camera else None
    summary(data,video)
