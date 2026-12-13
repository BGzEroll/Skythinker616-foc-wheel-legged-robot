import FreeCAD as App
import csv,Part
from pathlib import Path
root=Path(__file__).parent
for n in ['GB4310CP-10','WheelMotor3','WheelEnd','robot']:
    sh=Part.read(str(root/(n+'.step')))
    print(n,len(sh.Solids),sh.isValid(),sh.optimalBoundingBox(),flush=True)
doc=App.openDocument(str((root/'轮腿车-三孔轮端总装.FCStd')))
print('loaded',doc.Label,len(doc.Objects))
# 从实体圆柱面读取孔轴的 XZ 投影，比较两侧三孔、铜柱以及外小腿。
def axes(obj,radius):
    sh=obj.Shape.copy()
    sh.Placement=obj.getGlobalPlacement()
    result=set()
    for face in sh.Faces:
        c=face.Surface
        if isinstance(c,Part.Cylinder) and abs(c.Radius-radius)<1e-5 and abs(c.Axis.y)>.9999:
            result.add(complex(round(c.Center.x,5),round(c.Center.z,5)))
    return result

with (root/'parameters.csv').open(encoding='utf-8-sig') as f:
    expected={row['参数']:float(row['仿真拟用值']) for row in csv.DictReader(f) if row['仿真拟用值']}

def check_stack(outer,inner,rotor,yellow):
    spans=[]
    for obj in (outer,inner,rotor):
        sh=obj.Shape.copy()
        sh.Placement=obj.getGlobalPlacement()
        b=sh.optimalBoundingBox() if obj==rotor else next(face.optimalBoundingBox() for face in sh.Faces
               if isinstance(face.Surface,Part.Cylinder) and abs(face.Surface.Radius-15.85)<1e-5)
        spans.append(sorted([abs(b.YMin),abs(b.YMax)]))
    out,inside,motor=spans
    c=out[1]-inside[0]
    ring=axial_bounds(yellow)
    back=min(abs(ring.YMin),abs(ring.YMax))
    e=motor[1]-back
    print('E, 板与两侧铜柱合计 mm',round(e,4),round(back-out[1],4))
    assert abs(e-expected['轮电机三段总厚度'])<1e-5
    print(outer.Name, 'C, gap, D (mm)', round(c,4),round(out[0]-inside[1],4),round(motor[1]-inside[0],4))
    assert abs(c-expected['小腿轮端两片总厚度'])<1e-5
    assert abs(motor[1]-inside[0]-expected['轮端总厚度'])<1e-5

def axial_bounds(obj):
    sh=obj.Shape.copy()
    sh.Placement=obj.getGlobalPlacement()
    return sh.optimalBoundingBox()

for posts in (doc.OuterPosts,doc.InnerPosts,doc.OuterPosts001,doc.InnerPosts001):
    print(posts.Name,'铜柱长度 mm',round(axial_bounds(posts).YLength,4))

for deg in [15,45,65,33]:
    doc.Pose.Flex=deg
    doc.recompute()
    bad=[o.Name for o in doc.Objects if 'Invalid' in o.State]
    assert not bad, bad
    track=axial_bounds(doc.Tyre).Center.y-axial_bounds(doc.Tyre001).Center.y
    print('两胎中面间距 mm',round(track,4))
    assert abs(track-expected['左右轮距'])<1e-5
    check_stack(doc.Shin,doc.Shin001,doc.WheelRotor,doc.YellowRing)
    check_stack(doc.Shin002,doc.Shin003,doc.WheelRotor001,doc.YellowRing001)
    for suffix,leg in [('',doc.Shin),('001',doc.Shin002)]:
        for left,right,count in [
                (axes(doc.getObject('WheelRotor'+suffix),.9),axes(doc.getObject('Hub'+suffix),.8),3),
                (axes(doc.getObject('OuterPosts'+suffix),1.15),axes(leg,1.35),4)]:
            assert len(left)==len(right)==count
            error=max(min(abs(x-y) for x in right) for y in left)
            assert error<1e-5
            if count==3:
                pitch=expected['轮电机三孔节圆']*3**.5/2
                assert all(abs(abs(a-b)-pitch)<2e-5 for a in left for b in left if a!=b)
            print('角度',deg,'右' if suffix else '左',count,'孔，最大偏差 mm',error)
print('mass',sum(o.Mass_g for o in doc.Objects if 'Mass_g' in o.PropertiesList))
leg=App.openDocument(str(root/'LegVideo.FCStd'))
leg.recompute()
check_stack(leg.Shin,leg.Shin001,leg.WheelRotor,leg.YellowRing)
parts=leg.Objects
print('视频对照',len(parts))
for i,o in enumerate(parts):
    s=o.Shape
    assert s.isValid() and s.Volume>0,o.Name
    if 'Shin' in o.Name or 'Bolt' in o.Name:
        print(o.Name,s.optimalBoundingBox())
    for other in parts[:i]:
        if s.BoundBox.intersect(other.Shape.BoundBox):
            v=s.common(other.Shape).Volume
            assert v<1e-4,(o.Name,other.Name,v)
print('单腿实体无干涉')
