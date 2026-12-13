"""轮腿车实测版。用 FreeCAD 26.3 的 Python 在此目录构建。长度 mm，质量 g。"""
import FreeCAD as App
import csv
import json
import math
from pathlib import Path
import Part
import numpy as np

ROOT = Path(__file__).resolve().parent
V = App.Vector
Y, Z = V(0, 1, 0), V(0, 0, 1)
pi, sin, cos, sqrt = math.pi, math.sin, math.cos, math.sqrt
# 总装坐标 +X 向前，+Y 向左，+Z 向上。原点在两轮中心正下方的地面。
# 越过中面的位置均为绝对坐标。轮距、轮胎宽、电机厚度和电池外廓均待复核。
BATTERY = (70, 27, 28)
collections3d={}
# 关节端盖安装面到转子面 18，中心凸台另高 1。
INSET=63-(39.8+18)
DEFAULT_FLEX = 33
IVORY, DARK = "E7EBE8", "354056"
PURPLE, SILVER, BLACK = "716092", "B7C6D3", "202530"
PCB, GOLD, RUBBER = "217865", "E2AA45", "262A32"
with (ROOT / 'parameters.csv').open(encoding='utf-8-sig') as f:
    W = {r['参数']: float(r['仿真拟用值']) for r in csv.DictReader(f) if r['仿真拟用值']}
TIRE_R = W['装胎外径']/2
THIGH = W['大腿两轴中心距 l1、l4']
SHIN = W['小腿两轴中心距 l2、l3']
WHEEL_PITCH = W['小腿轮端对角孔距']  # 铜柱与小腿共用实测孔距
# 同侧两根大腿反向安装，膝端平面为 68、69。暂按两膝间隔相等解算。
STACK = W['小腿轮端两片总厚度']
MOTOR_DEPTH = W['轮电机三段总厚度']
KNEE_GAP = (STACK - 2*5 + (69-68))/2
INNER_Y = 69-KNEE_GAP-7
OUTER_Y = 68+KNEE_GAP
FOOT = OUTER_Y+5
# 按实测 D 定位输出端面，再从轮毂安装面退到轮胎中面。
OUTPUT_Y = FOOT-INSET-STACK + W['轮端总厚度']
HUB_OFFSET = 13-3.7
TRACK = 2*(OUTPUT_Y-HUB_OFFSET)
HIP = W['同侧两关节电机轴距 l5']/2
D = App.newDocument('Measured')
D.Label = '轮腿车-三孔轮端总装'
colors = {}
items = []
moving = {}
pose = D.addObject('App::VarSet','Pose')
pose.Label = '00  姿态调节  ·  Flex 大腿角度'
pose.addProperty('App::PropertyAngle','Flex','01 运动','两侧对称，建议 15° 到 65°，相对于水平向外方向')
pose.Flex = DEFAULT_FLEX
kx = f'({HIP} mm + {THIGH} mm * cos(.Flex))'
low = f'acos({kx} / ({SHIN} mm))'
kz = f'{TIRE_R} mm + {SHIN} mm * sin({low})'
for name,kind,expr,tip in [
    ('KneeX','Length',kx,'膝轴前后偏移'),
    ('LowerAngle','Angle',low,'小腿与水平面夹角'),
    ('KneeZ','Length',kz,'膝轴离地高度'),
    ('HipZ','Length',f'{kz} + {THIGH} mm * sin(.Flex)','关节电机轴离地高度')]:
    pose.addProperty('App::Property'+kind,name,'02 解算',tip)
    pose.setExpression(name,expr)
    pose.setEditorMode(name,1)

def assembly(name,label,x,z,angle='0 deg'):
    group = D.addObject('App::Part',name)
    group.Label = label
    group.Origin.Visibility=False
    expr = f'create(<<placement>>; vector({x}; 0 mm; {z}); rotation(vector(0; 1; 0); {angle}))'
    group.setExpression('Placement',expr)
    return group

def part(group,name,label,shape,colour,mass=0,note='几何细节，质量已计入所属组件'):
    o = D.addObject('Part::Feature',name)
    group.addObject(o)
    o.Label = label+" · "+group.Label[:3] if group.Name!="BodyFrame" else label
    o.Shape = shape
    o.addProperty('App::PropertyFloat','Mass_g','Simulation','克，0 表示并入组件或忽略')
    o.Mass_g = mass
    o.addProperty('App::PropertyString','SourceNote','Simulation','尺寸与质量说明')
    o.SourceNote = note
    colors[o.Name] = colour
    items.append((group,o))
    return o

def box(x,y,z,a,b,c):
    return Part.makeBox(a,b,c,V(x-a/2,y-b/2,z-c/2))

def yc(x,y,z,r,h):
    return Part.makeCylinder(r,h,V(x,y,z),Y)

def zc(x,y,z,r,h):
    return Part.makeCylinder(r,h,V(x,y,z),Z)

def ring(x,y,z,r,inside,h):
    return yc(x,y,z,r,h).cut(yc(x,y-1,z,inside,h+2))

def fillet(sh,r,axis):
    edges=[e for e in sh.Edges if abs(e.tangentAt(e.FirstParameter).dot(axis))>.99999]
    return sh.makeFillet(r,edges)

def slab(x,y,z,a,b,c,r):
    return fillet(box(x,y,z,a,b,c),r,Z)

def polygon(points,delta):
    p=[V(*v) for v in points]
    return Part.Face(Part.makePolygon(p+[p[0]])).extrude(delta)

def prof(points,y,h,r=0):
    sh=polygon([(x,y,z) for x,z in points],Y*h)
    return fillet(sh,r,Y) if r else sh

def pattern(r,n=4,phase=0):
    return [(r*cos(phase+2*pi*i/n),r*sin(phase+2*pi*i/n)) for i in range(n)]

def slot(x,y,z,length,width,height,deg=0):
    sh=slab(x,y,z,length,width,height,width/2-.01)
    if deg:
        sh.rotate(V(x,y,0),Z,deg)
    return sh

def compound(*shapes):
    return Part.makeCompound(list(shapes))

def union(base,more):
    return base.fuse(more).removeSplitter()

def mirror(sh,side):
    return sh if side>0 else sh.mirror(V(),Y)

def chassis():
    # 两面桥板。Z=0 为关节轴平面，外板 Y=±30，凸柱端 Y=±39.8。
    outline=[(-20,26),(-20,16),(-17,10),(-17,-10),(-20,-16),(-20,-26),
             (20,-26),(20,-16),(17,-10),(17,10),(20,16),(20,26)]
    top=polygon([(x,y,16) for x,y in outline],5*Z)
    top=top.cut([slab(0,0,18.5,18,25,7,1)]+
                [slot(0,s*23.3,18.5,15,4,7) for s in (-1,1)])
    bottom=union(box(0,0,-18.5,40,52,5),[slab(0,0,-18.5,60.5,29.8,5,2)])
    holes=[slab(0,0,-18.5,19.6,9.8,7,1.6)]
    # 两端 D 形口，圆弧朝内。斜槽位置、圆角和角度按底面照片近似。
    for s in (-1,1):
        holes.append(slot(0,s*19.2,-18.5,17.6,2.6,7))
        x=30.25-4.2-9.3+3.75
        end=slab(s*(x+2.775),0,-18.5,5.55,7.5,7,1)
        holes.append(end.fuse(zc(s*x,0,-22,3.75,7)))
        for t in (-1,1):
            holes.append(zc(s*15.36,t*19.25,-22,1.15,7))
            for a in (6,13.8):
                holes.append(slot(s*a,t*11.65,-18.5,7.8,3,7,60*s*t))
    bottom=bottom.cut(holes)
    pillars=[(a*15.3635,b*19.5) for a in (-1,1) for b in (-1,1)]
    top=union(top,[zc(x,y,21,2.3,5) for x,y in pillars])
    top=top.cut([zc(x,y,15,1.125,12) for x,y in pillars])
    plate=union(box(0,28,0,2*HIP,4,49),[yc(x,26,0,24.5,4) for x in (-HIP,HIP)])
    pads,drill=[],[]
    for x in (-HIP,HIP):
        drill.append(yc(x,25,0,4.25,6))
        for radius,h,outer,inner in [(19.25,9.8,2.125,1.25),(8,4.4,2,1.125)]:
            for dx,z in pattern(radius,4,pi/4):
                pads.append(yc(x+dx,30,z,outer,h))
                drill.append(yc(x+dx,25,z,inner,h+6))
        for dx,z in pattern(12.4):
            drill.append(yc(x+dx,25,z,3.6,6))
        for dx,z in pattern(18.1):
            drill.append(yc(x+dx,25,z,2,6))
    drill += [prof([(-6,-7),(6,-7),(3,7),(-3,7)],25,6,1.6)]
    plate=union(plate,pads).cut(drill)
    return union(top,[plate,mirror(plate,-1),bottom])

def upper():
    # 四孔 25 分布圆，大腿根部向内增厚。
    sh=prof([(0,-16.6),(THIGH,-9.7),(THIGH,9.7),(0,16.6)],69,5)
    sh=union(sh,[yc(0,63,0,17,11),yc(THIGH,69,0,10,5)])
    holes=[yc(0,62,0,8,13),yc(THIGH,68,0,2.1,8),
           yc(THIGH,68,0,5.1,3),yc(THIGH,72.5,0,3.6,2.5)]
    holes += [yc(x,62,z,1.6,13) for x,z in pattern(12.5)]
    for s in (-1,1):
        holes.append(prof([(14.5,10.7*s),(39,7.6*s),(30,1.8*s)],68,7,1.05))
    holes += [prof([(17.8,-5.6),(26,0),(17.8,5.6)],68,7,.9),
              prof([(34,0),(39,-3.7),(39,3.7)],68,7,.8)]
    return sh.cut(holes)

def lower(y,outer):
    # 膝端保持 Ø20，轮端按实测扩大。轴距优先于外形总长。
    # 群模型的 7 mm 仅在膝端，轴承座朝向远离大腿的一面。
    base=y if outer else y+2
    sh=prof([(0,-9.8),(SHIN,-9.8),(SHIN,9.8),(0,9.8)],base,5)
    sh=union(sh,[yc(0,y,0,10,7),yc(SHIN,base,0,15.85,5)])
    holes=[yc(0,y-1,0,2.1,9),yc(0,y+3 if outer else y-1,0,6.1,5),
           yc(0,y-1 if outer else y+6,0,5.1,2),
           yc(SHIN,base-1,0,2.1,7),yc(SHIN,base-1,0,6.1,2.5),yc(SHIN,base+3.5,0,5.1,2.5)]
    # 采用对角 21.5（相邻约 15.2），角度沿用群模型。
    for dx,z in pattern(WHEEL_PITCH/2,4,pi/4):
        holes += [yc(SHIN+dx,y-1,z,1.35,9),yc(SHIN+dx,base+4,z,2.5,2)]
    windows=[[(10.8,4.8),(10.8,-6.7),(31,-6.7)],
             [(14,6.7),(36,-5.3),(56,6.7)],[(42,-6.7),(62,5),(84,-6.7)],
             [(68,6.7),(89,6.7),(89,-4.8)]]
    return sh.cut(holes+[prof(tri,base-1,7,1.1) for tri in windows])


# 轮毂与电机输出面共用孔位，F 粗测相符。
HUB_HOLES = pattern(W['轮电机三孔节圆']/2,3,pi/2)

def hub():
    m=TRACK/2
    rim=ring(0,m-13,0,24,21.75,26)
    pieces=[ring(0,m+j,0,26.5,24,2.5) for j in (-13,10.5)]
    pieces.extend(ring(0,m+j,0,25.6,24,1.2) for j in (-7,5.8))
    # 端面内缘半径 16.8，轮辐宽约 6.4。
    pieces += [ring(0,m+HUB_OFFSET,0,21.75,16.8,3.7),yc(0,m+HUB_OFFSET,0,4.8,3.7)]
    for angle in (0,120,-120):
        bar=box(0,m+HUB_OFFSET+3.7/2,8.7,6.4,3.7,17.4)
        bar.rotate(V(),Y,angle)
        pieces.append(bar)
    sh=union(rim,pieces)
    # 轮辐与轮圈交界处圆角。
    edges=[e for e in sh.Edges if abs(e.Length-3.7)<.001 and 16<math.hypot(e.CenterOfMass.x,e.CenterOfMass.z)<17]
    sh=sh.makeFillet(1.4,edges)
    return sh.cut([yc(x,m+8,z,.8,6) for x,z in HUB_HOLES])

def tyre():
    m=TRACK/2
    core=ring(0,m-13,0,TIRE_R-1.2,26.5,26)
    core=core.makeFillet(2.2,[e for e in core.Edges if e.Length>180])
    core=union(core,[ring(0,m-10.5,0,26.5,25.6,21)])
    # 中间花纹与两侧交错。花纹和胎体按同一零件计重。
    treads=[]
    for offset,w,phase in [(-10.5,6,0),(-3.9,7.8,5),(4.5,6,0)]:
        block=Part.makeCylinder(TIRE_R,w,V(0,m+offset,0),Y,8).cut(yc(0,m+offset-1,0,TIRE_R-1.2,w+2))
        for i in range(36):
            b=block.copy()
            b.rotate(V(),Y,10*i+phase-4)
            treads.append(b)
    return core.fuse(treads)

import Mesh
from functools import lru_cache

@lru_cache(None)
def substrate(name):
    s=Part.Shape()
    s.read(str(ROOT/'cache'/(name+'.brp')))
    return s

@lru_cache(None)
def meshdata(key):
    return Mesh.Mesh(str(ROOT/'cache'/(key+'.stl')))

def pcb(group,key,label,name,pl):
    sh=substrate(name).copy()
    sh.Placement=pl.multiply(sh.Placement)
    mass=W['主控板组件质量' if name=='WROOM' else '单块电机驱动板质量']
    part(group,key,label+'  ·  '+name,sh,'115536',mass,'立创 EDA 实际板框与钻孔，厚 1.6 暂定。质量含板上元件，按板体均布')
    titles=dict(Gold='镀金件与电源插头',Metal='引脚和屏蔽罩',Chip='芯片',Ceramic='阻容器件',White='插座和标记',Copper='覆铜和线路',Ink='丝印')
    for k,col in json.loads((ROOT/'cache'/(name+'.json')).read_text()).items():
        if k=='Header':continue
        o=D.addObject('Mesh::Feature',key+k)
        group.addObject(o)
        o.Label=label+' · '+titles[k]
        o.Mesh=meshdata(name+k)
        o.Placement=pl
        colors[o.Name]=col
    if name=='WROOM': tvs=box(-13.716,5.3086,2.63,4.55,2.7,2)
    else: tvs=box(11.97,2.47,2.63,2.7,4.55,2)
    tvs.Placement=pl.multiply(tvs.Placement)
    part(group,key+'TVS',label+' · SMAJ18CA',tvs,BLACK,0,'原库无模型，按 DO-214AC 估计包络')

def controller(body):
    # 标准版板图原点在 MPU6050，板框中心 Y=8.1635。让 XT30 朝 +X。
    pcb(body,'MainBoard','主控板','WROOM',App.Placement(V(8.1635,0,26),App.Rotation(Z,90)))
    part(body,'MainScrews','主控板固定螺钉',compound(*[zc(x,y,27.601,2,1) for x in (-15.3635,15.3635) for y in (-19.5,19.5)]),SILVER)
    l,w,h=BATTERY
    battery=box(0,0,-16+h/2,l,w,h)
    battery=battery.makeFillet(2.4,battery.Edges)
    part(body,'Battery','XN · 1200 mAh · 106.8 g',battery,'F1F0EE',W['动力电池组质量'],'外形按照片及群清单近似，五线平衡头推测 4S，位置待核')
    part(body,'BatteryBand','电池标识',compound(box(-7,0,-16+h+.06,48,22,.12),box(-7,-w/2-.06,-2,48,.12,20)),BLACK)
    part(body,'LabelGold','金色标签',compound(box(-7,0,-16+h+.18,47,13,.12),box(-7,-w/2-.18,-2,47,.12,12)),GOLD)
    # 线束从前端分出，只示意电池自带的引线，不定义整车布线。
    def lead(y,z,r,pts):
        curve=Part.BezierCurve()
        curve.setPoles([V(l/2,y,z)]+[V(*p) for p in pts])
        sections=[Part.Wire([Part.makeCircle(r,curve.value(t),curve.tangent(t)[0])]) for t in np.linspace(0,1,16)]
        return Part.makeLoft(sections,True,False)
    for i,col in enumerate(['BF3833','252833']):
        y=-9-i*4
        part(body,'Cable','电池电源引线',lead(y,-1,1.36,[(60,y,-1),(54,y,27),(39,y,31),(31,y,31)]),col)
    part(body,'PowerPlug','XT30 外壳示意',slab(25.05,-11.6,30.4,11.9,13,6.6,.9),'E7A127')
    wires=[lead(4+1.7*i,-1,.58,[(54,4+1.7*i,-1),(53,4+1.7*i,9),(44,4+1.7*i,11),(41,4+1.7*i,11)]) for i in range(5)]
    part(body,'BalanceBlack','平衡线',compound(*wires[:4]),BLACK)
    part(body,'BalanceRed','平衡正线',wires[-1],'B63425')
    part(body,'Balance','五位平衡插头',slab(38,7.4,11,6,13,5,.65),IVORY)

def driver(g,side,x,y,key,label):
    # 正面朝车内，底面 AS5600 朝电机，右侧为整板绕 Z 转 180°。
    rot=App.Rotation(Z,0 if side>0 else 180).multiply(App.Rotation(V(1,0,0),90))
    pcb(g,key,label,'FOCNANO',App.Placement(V(x,y*side,0),rot))

def joint(group,side,which,x,d0,d1):
    # 钢制五金按等效实体分配质量，不模拟螺纹和滚珠。
    d0-=INSET
    d1-=INSET
    def add(key,name,sh,col,wt=0):
        part(group,key,name,mirror(sh,side),col,wt,'单件实测，位置随关节，外形简化')
    # 视频中轮端螺母朝车身，膝端的螺母在黑色大腿侧。
    head=d0-2 if which=='inner' else d1
    seat=d1 if which=='inner' else d0-2.3
    add('Bolt','关节螺栓',compound(yc(x,d0,0,1.98,d1-d0),yc(x,head,0,3.45,2)),SILVER,W['单件大螺丝质量'])
    nut=prof([(x+a,b) for a,b in pattern(3.94,6)],seat,2.3).cut(yc(x,seat-1,0,2,4))
    add('Nut','关节螺母',nut,'A0A7B4',W['单件螺母质量'])
    start=d1-4 if which=='outer' else d0
    add('Bearing','关节轴承',ring(x,start,0,6,2,4),SILVER,W['单件深沟球轴承质量'])

def motor(body,arm,side,x,suffix):
    first=len(items)
    # GB4310CP-10，无编码器盖。轴向起点为侧柱端，Ø16.6 凸台高 1。
    def add(g,key,label,sh,col,wt=0,note='计入关节电机总质量'):
        sh.translate(V(x if g==body else 0,-1,0))
        return part(g,key,suffix+' · '+label,mirror(sh,side),col,wt,note)
    base=union(ring(0,40.8,0,23.5,2.5,1.2),[ring(0,39.8,0,8.3,2.5,1)])
    holes=[yc(a,39,b,1.25,5) for a,b in pattern(19.25,4,pi/4)]
    # 商品图未标辅助孔相位，取图示角度。出线位置按照片示意。
    holes+=[yc(13.75*cos(t),39,13.75*sin(t),1,5) for t in (3*pi/4,5*pi/4,-pi/12)]
    holes+=[yc(-14.5,40,z,.6,3) for z in (-2,0,2)]
    holes.append(box(-20.5,40.92,0,9,.46,8))
    add(body,'HipBase','定子端盖 · 4×M2.5 / 3×M2',base.cut(holes),DARK)
    add(body,'HipStator','定子内芯示意',ring(0,42,0,21.5,6.35,10),'63525A')
    add(body,'HipShaft','轴套',ring(0,42,0,6.3,2.5,12.7),SILVER)
    add(body,'HipSensor','磁铁占位',yc(0,39.8,0,2.45,1.8),BLACK)
    # 输出端 8 个 M3 分属两个节圆，Ø25 的四孔与大腿同相。
    face=ring(0,54.8,0,24.5,6.3,4)
    face=face.makeChamfer(.85,[e for e in face.Edges if e.Length>150 and e.CenterOfMass.y>58])
    cutters=[yc(a,54,b,1.5,6) for r,ang in [(12.5,0),(11,pi/4)] for a,b in pattern(r,4,ang)]
    add(arm,'HipRotor','转子输出端 · Ø25 / Ø22',face.cut(cutters),'242A37')
    add(arm,'HipRim','转子侧缘',compound(ring(0,42.2,0,24.5,22.1,1.2),ring(0,53.6,0,24.5,22.1,1.2)),'232737')
    add(arm,'HipBell','GB4310CP-10 · Ø49 × 19',ring(0,43.4,0,24.5,22.1,10.2),PURPLE)
    mass=add(body,'HipCore','关节电机 · 112.2 g',ring(0,52,0,21.5,6.35,2.7),'595769',W['单颗关节电机质量'],'总质量计于此，惯量按电机各部件总体积估计。转子轴惯量见 RotorJ')
    mass.addProperty('App::PropertyFloat','RotorJ','Simulation','商品图轴向转子惯量 kg m²，未重复计入总质量')
    mass.RotorJ=161e-7
    collections3d[mass.Name]=items[first:]
    driver(body,side,x,36.0,'HipDriver',suffix+'驱动板')

def wheel_motor(mount,wheel,side,end):
    # 朝车轮是 +Y。输出面与轮毂内面贴合，背面铜柱伸到外侧小腿。
    def add(g,key,label,sh,col,wt=0,note='轮端照片估算，未单独计重'):
        return part(g,key,label,mirror(sh,side),col,wt,note)
    r=W['轮电机外径']/2
    pitch=WHEEL_PITCH/2
    pcb_r=W['轮端驱动板外径']/2
    # E 固定总长，黄色层和红色段暂沿用原估值，余量归黑色外壳。
    back=end-MOTOR_DEPTH
    stat=back+3.5
    rotor_face=stat+4
    foot=FOOT-INSET
    board_t=1.6
    # 两侧铜柱未单独测量，暂将板放在小腿与黄色层正中。
    face=(foot+back-board_t)/2
    rear=face+board_t
    holes=pattern(pitch)
    first=len(items)
    cap=ring(0,stat,0,r,5.4,3.85)
    cap=cap.cut([yc(a,stat-.1,b,1.15,3.2) for a,b in holes])
    mass=add(mount,'WheelMotor','轮电机 · 红色端盖',cap,'C3372E',W['单颗轮端电机质量'],'单颗实测43 g。型号、转子惯量、极对数未知。内部仅示意，质量以整颗等效分配')
    rotor=union(ring(0,rotor_face,0,r,r-1.2,end-rotor_face),[ring(0,end-3,0,r-1.2,4.1,3)])
    rotor=rotor.makeChamfer(.65,[e for e in rotor.Edges if e.Length>5.9*r and e.CenterOfMass.y>end-.01])
    rotor=rotor.cut([yc(a,end-3.1,b,.9,3.2) for a,b in HUB_HOLES])
    add(wheel,'WheelRotor','输出面 · 三孔约120°均布',rotor,'252932',0,'三段合计实测 18.4 mm，分段估算。与轮毂共用三孔，F 粗测相符，孔径与牙型未核实')
    add(wheel,'WheelShaft','中心金属轴套',ring(0,stat-2,0,4.1,3.25,end-stat+2),SILVER)
    add(wheel,'MagnetSeat','磁环座示意',ring(0,back-1,0,5.2,4.1,stat-back+1),'77787F')
    add(wheel,'RadialMagnet','磁环示意',ring(0,back-2.3,0,4.9,1.4,1.3),'BDB5A7')
    add(mount,'WheelBearing','轴承示意',ring(0,stat+.1,0,5.3,4.12,3.6),SILVER)
    add(mount,'WheelCore','定子内芯示意',ring(0,rotor_face+1,0,r-3,5.4,4.6),'8D6452')
    add(wheel,'WheelMagnets','转子磁钢示意',ring(0,rotor_face+.1,0,r-1.2,r-2.6,7.3),'777781')
    collections3d[mass.Name]=items[first:]
    cover=ring(0,back,0,r-.1,5.4,3.5).cut([yc(a,back-.1,b,1.32,3.8) for a,b in holes])
    add(mount,'YellowRing','黄色环层 · 用途待核',cover,'F8BD2A')
    board=yc(0,face,0,pcb_r,board_t).cut([yc(a,face-.1,b,1.38,2) for a,b in holes]+
          [yc(a,face-.1,b,3,2) for a,b in pattern(pcb_r+2.25)]+
          [yc(-13.25,face-.1,b,.4,2) for b in (-3.81,-1.27,1.27,3.81)])
    add(mount,'WheelDriver','轮端黑色驱动板 · 照片近似',board,'202332',W['单块电机驱动板质量'],'按实物形状近似，非 FOCNANO 原板。4.4 g，含元件')
    def standoff(a,b,y,length):
        s=prof([(a+i,b+j) for i,j in pattern(2.35,6,pi/6)],y,length)
        return s.cut(yc(a,y-.1,b,1.15,length+.2))
    for key,y,length in [('OuterPosts',foot,face-foot),('InnerPosts',rear,back-rear)]:
        add(mount,key,'六角铜柱 · '+('小腿侧' if y==foot else '电机侧'),compound(*[standoff(a,b,y,length) for a,b in holes]),'C19344')
    add(mount,'Sensor','背面磁编码器占位',box(0,rear+.82,0,5.8,1.64,4),'303039')
    def chip(x,z,w,h,d,angle=45):
        s=box(x,face-d/2,z,w,d,h)
        s.rotate(V(x,0,z),Y,angle)
        return s
    add(mount,'WheelIc','主控与接口芯片示意',compound(chip(0,0,7,7,1.35),chip(-7.4,7.1,3.3,3.3,1),chip(-5.6,-6.4,4,3.5,1.4),chip(6.6,-5.3,2.3,4.1,1.6)),'343843')
    leads=[]
    for ang in (45,135,225,315):
        for i in range(12):
            s=box(.5*(i-5.5),face-.24,3.95,.22,.48,.9)
            s.rotate(V(),Y,ang)
            leads.append(s)
    add(mount,'WheelPins','主控引脚示意',compound(*leads),SILVER)
    add(mount,'WheelSocket','线束插座示意',chip(9.5,-9.5,6.8,5,3.75,-45),'E4E1D6')
    add(mount,'WheelSmd','阻容件示意',compound(*[chip(x,z,a,b,.82) for x,z,a,b in
        [(-5,11,2.9,1.55),(4.7,11.3,2,1.4),(6.8,9.3,1.4,.75),(8.7,7.3,1.4,.75),
         (10.6,5.3,1.5,.8),(5,7.5,1.5,.8),(7.3,5.4,1.5,.8),(-9.9,4.9,1.6,.8),
         (-10.5,-5.8,1.5,.8),(-8.6,-7.7,1.6,.8),(-6.7,-9.6,1.6,.8),(4.2,-9.1,1.5,.8)]]),'C7A47A')

def wheel(side,title,wheelmesh,tread):
    z=f'{TIRE_R} mm'
    mount=assembly('Axle',title+'轮端  ·  电机与关节','0 mm',z)
    moving[mount.Name] = ('wheel',side,0)
    wheel=assembly('Wheel',title+'车轮  ·  三辐轮毂与轮胎','0 mm',z)
    def add(group,key,label,sh,col,wt=0,note=''):
        return part(group,key,label,mirror(sh,side),col,wt,note)
    joint(mount,side,'wheel',0,FOOT-STACK-2.5,FOOT)
    end=OUTPUT_Y
    carrier=assembly('Carrier',title+'轮电机及黑色驱动板','0 mm',z,'135 deg - Pose.LowerAngle')
    wheel_motor(carrier,wheel,side,end)
    add(wheel,'Hub','三辐轮毂  ·  Ø53',wheelmesh,IVORY,W['单只裸轮毂质量'],'与轮电机共用三孔，F 粗测相符，孔径暂用 1.6')
    add(wheel,'Tyre','橡胶胎  ·  Ø65',tread,RUBBER,W['单条轮胎质量'],'35.9 − 15 g，胎宽与花纹简化')

def build():
    body=assembly('BodyFrame','01  车身  ·  机架与电子件','0 mm','Pose.HipZ')
    part(body,'Chassis','一体底板  ·  79.6 mm',chassis(),IVORY,W['一体式底板打印件质量'],'侧柱 9.8，侧板外宽 60，顶部 25×18 底部 9.8×19.6；轮廓和斜槽定位近似')
    controller(body)
    up=upper()
    up.translate(V(0,-INSET,0))
    # 绕大腿长轴翻面，保留电机贴合面和两轴中心距。
    front=up.copy()
    front.rotate(V(0,68.5-INSET,0),V(1,0,0),180)
    inner,outer=lower(INNER_Y-INSET,False),lower(OUTER_Y-INSET,True)
    hw,ty=hub(),tyre()
    for side,title in [(1,'左'),(-1,'右')]:
        for sign,label in [(1,'前'),(-1,'后')]:
            prefix=title+label
            ang='Pose.Flex' if sign>0 else '180 deg - Pose.Flex'
            a=assembly('Upper',prefix+'大腿',f'{sign*HIP} mm','Pose.HipZ',ang)
            moving[a.Name]=('upper',side,sign)
            motor(body,a,side,HIP*sign,prefix)
            part(a,'Thigh','大腿  ·  50 mm',mirror(front if sign>0 else up,side),BLACK,W['单根大腿打印件质量'],'轴距沿用已核对的 4310 大腿，前后翻面安装待实装核对，镂空近似')
            part(a,'HipCaps','固定螺钉',mirror(compound(*[yc(x,74-INSET,z,2.45,1.45) for x,z in pattern(12.5)]),side),BLACK)
            ang='180 deg - Pose.LowerAngle' if sign>0 else 'Pose.LowerAngle'
            b=assembly('Lower',prefix+'小腿',f'{sign} * Pose.KneeX','Pose.KneeZ',ang)
            moving[b.Name]=('lower',side,sign)
            part(b,'Shin','小腿  ·  105 mm',mirror(outer if sign>0 else inner,side),IVORY,W['单根小腿打印件质量'],'轴距暂按 105，轮端 Ø31.7，四孔节圆 Ø21.5')
            if sign>0:
                joint(b,side,'outer',0,63,OUTER_Y+7)
            else:
                joint(b,side,'inner',0,INNER_Y,74)
        wheel(side,title,hw,ty)
    D.recompute()
    print('BUILD',len(items),len(D.Objects),pose.HipZ,flush=True)


def placed(group,o):
    sh=o.Shape.copy()
    sh.Placement=group.Placement.multiply(sh.Placement)
    return sh

def verify():
    bad=[o.Name for g,o in items if not o.Shape.isValid() or o.Shape.Volume<=0]
    print('无效对象',bad,flush=True)
    assert not bad
    for g,o in items:
        if o.Name.rstrip('0123456789') in ('Chassis','Hub','Thigh','Shin'):
            assert len(o.Shape.Solids)==1, o.Name
    report=[]
    tested=set()
    for angle in [DEFAULT_FLEX,15,45,65]:
        pose.Flex=angle
        D.recompute()
        shapes=[(g,o,placed(g,o)) for g,o in items]
        overlaps=[]
        gap=0
        dims=App.BoundBox()
        for i,(g,o,s) in enumerate(shapes):
            dims.add(s.optimalBoundingBox())
            if g.Name in moving:
                kind,side,sign=moving[g.Name]
                if kind=='upper':
                    diff=g.Placement.multVec(V(THIGH,0,0))-V(sign*pose.KneeX.Value,0,pose.KneeZ.Value)
                    gap=max(gap,diff.Length)
                if kind=='lower':
                    diff=g.Placement.multVec(V(SHIN,0,0))-V(0,0,TIRE_R)
                    gap=max(gap,diff.Length)
            for g2,o2,s2 in shapes[:i]:
                pair=(o.Name,o2.Name)
                if pair in tested:
                    continue
                if g==g2 or (g.Name.startswith(('Wheel','Axle')) and g2.Name.startswith(('Wheel','Axle'))):
                    tested.add(pair)
                if not s.BoundBox.intersect(s2.BoundBox):
                    continue
                a,b=s.BoundBox,s2.BoundBox
                if min(min(getattr(a,k+'Max'),getattr(b,k+'Max'))-max(getattr(a,k+'Min'),getattr(b,k+'Min')) for k in 'XYZ')<1e-5:
                    continue
                volume=s.common(s2).Volume
                if volume>1e-4:
                    overlaps.append([*pair,round(volume,5)])
                    print('相交',angle,overlaps[-1],flush=True)
        print('姿态',angle,pose.HipZ.Value,'闭环误差',gap,'包围盒',dims,'干涉数',len(overlaps),flush=True)
        report.append(dict(deg=angle,hip_z_mm=pose.HipZ.Value,closure_mm=gap,intersections_mm3=overlaps,
                           size_mm=[dims.XLength,dims.YLength,dims.ZLength],ground_min_mm=dims.ZMin))
        assert gap<1e-6 and abs(dims.ZMin)<1e-5 and not overlaps
    pose.Flex=DEFAULT_FLEX
    D.recompute()
    (ROOT/'checks.json').write_text(json.dumps(report,indent=2),encoding='utf8')

def inertia():
    # 按每个赋质量对象的几何体均匀分配密度。装配坐标系下的质心惯量。
    values=[]
    records=[]
    for g,o in items:
        if not o.Mass_g:
            continue
        solids=[s for g2,o2 in collections3d.get(o.Name,[(g,o)]) for s in placed(g2,o2).Solids]
        mass=o.Mass_g/1000
        volume=sum(s.Volume for s in solids)
        pts=[(s.Volume*mass/volume,np.array(list(s.CenterOfMass))*.001,s.MatrixOfInertia) for s in solids]
        c=sum(w*r for w,r,i in pts)/mass
        tensor=np.zeros((3,3))
        for w,r,i in pts:
            tensor+=np.array(i.A).reshape(4,4)[:3,:3]*(mass/volume)*1e-6
            v=r-c
            tensor+=w*(np.eye(3)*v.dot(v)-np.outer(v,v))
        values.append((mass,c,tensor))
        records.append([g.Label,o.Name,o.Label,mass,*c,*tensor[np.triu_indices(3)]])
    total=sum(w for w,c,i in values)
    com=sum(w*c for w,c,i in values)/total
    inertia=np.zeros((3,3))
    for w,c,i in values:
        v=c-com
        inertia+=i+w*(np.eye(3)*v.dot(v)-np.outer(v,v))
    print('质量 kg',total,'质心 m',com,'惯量',inertia,flush=True)
    assert abs(com[1]) < 0.0001
    assert abs(1000*total-W['已统计零件质量合计'])<1e-5
    records.append(['整车','Robot','默认姿态估算',total,*com,*inertia[np.triu_indices(3)]])
    with (ROOT/'inertia.csv').open('w',encoding='utf-8-sig',newline='') as f:
        writer=csv.writer(f)
        writer.writerow(['运动组','对象','名称','kg','x_m','y_m','z_m','Ixx_kg_m2','Ixy','Ixz','Iyy','Iyz','Izz'])
        writer.writerows(records)

def generate():
    build()
    inertia()
    D.saveAs(str(ROOT/'geometry.FCStd'))
    (ROOT/'colors.json').write_text(json.dumps(colors),encoding='utf8')
    verify()
    for k,filename in [('HipCore','GB4310CP-10'),('WheelMotor','WheelMotor3')]:
        pieces=[placed(g,o) for g,o in collections3d[k]]
        center=V(HIP,38.8,pose.HipZ.Value) if k=='HipCore' else V(0,OUTPUT_Y-MOTOR_DEPTH-2.3,TIRE_R)
        sh=compound(*pieces)
        sh.translate(-center)
        sh.exportStep(str(ROOT/(filename+'.step')))
    compound(*[placed(g,o) for g,o in items if g.Name=='Carrier' or o.Name in ['WheelRotor','WheelShaft','RadialMagnet','MagnetSeat','WheelMagnets']]).exportStep(str(ROOT/'WheelEnd.step'))
    Part.makeCompound([placed(g,o) for g,o in items]).exportStep(str(ROOT/'robot.step'))
