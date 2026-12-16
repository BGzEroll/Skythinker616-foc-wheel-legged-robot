"""用源模型的角度表达式独立生成等效的对称姿态，使用相同的支柱局部避空。"""
import FreeCAD as App, Part, Mesh, json, itertools
from pathlib import Path
root=Path(__file__).resolve().parent
doc=App.openDocument(str(root/'source.FCStd'))
doc.Chassis.Shape=doc.Chassis.Shape.cut(Part.makeBox(6,2,1,App.Vector(12.3635,-17.80,25.35)))
items=[o for o in doc.Objects if o.TypeId=='Part::Feature']
print(len(items),[o.Name for o in items if not o.Shape.isValid() or o.Shape.Volume<=0],flush=True)
def world(o):
    s=o.Shape.copy()
    s.Placement=o.getGlobalPlacement()
    return s
def axes(o,r,axis=1):
    a=set()
    for face in world(o).Faces:
        c=face.Surface
        if isinstance(c,Part.Cylinder) and abs(c.Radius-r)<1e-4 and abs(c.Axis[axis])>.9999:
            a.add(complex(round(c.Center.x,6),round(c.Center.z if axis==1 else c.Center.y,6)))
    return a
def match(a,b,n):
    assert len(a)==n and len(b)>=n,(a,b,n)
    return max(min(abs(x-y) for y in b) for x in a)
def get(key,i):
    return doc.getObject(key+('%03d'%i if i else ''))
static=set()
report=[]
for angle in (33,15,20,25,30,35,40,45,50,55,60,65):
    doc.Pose.Flex=angle
    doc.recompute()
    tested=0
    clashes=[]
    geo=[(p,world(p)) for p in items]
    for (p,s),(q,t) in itertools.combinations(geo,2):
        pair=(p.Name,q.Name)
        if pair in static:continue
        if p.getParentGeoFeatureGroup()==q.getParentGeoFeatureGroup():static.add(pair)
        a,b=s.BoundBox,t.BoundBox
        if not a.intersect(b):continue
        if min(min(getattr(a,k+'Max'),getattr(b,k+'Max'))-max(getattr(a,k+'Min'),getattr(b,k+'Min')) for k in 'XYZ')<1e-5:continue
        tested+=1
        hit=s.common(t).Volume
        if hit>1e-4:clashes.append([*pair,hit])
    row=dict(deg=angle,booleans=tested,interference_mm3=clashes)
    print(row,flush=True)
    for i in range(2):
        suffix=('L','R')[i]
        row['wheel_'+suffix]=match(axes(get('Hub',i),.8),axes(get('WheelRotor',i),.9),3)
        row['posts_'+suffix]=match(axes(get('OuterPosts',i),1.15),axes(get('Shin',2*i),1.35),4)
        for k in [2*i,2*i+1]:
            row['thigh_'+str(k)]=match(axes(get('Thigh',k),1.6),axes(get('HipRotor',k),1.5),4)
    row['controller']=match(axes(doc.MainBoard,1.35,2),axes(doc.Chassis,1.125,2),4)
    left,right=(world(t).optimalBoundingBox(False) for t in (doc.Tyre,doc.Tyre001))
    row['track_mm']=left.Center.y-right.Center.y
    row['outer_mm']=left.YMax-right.YMin
    row['inner_mm']=left.YMin-right.YMax
    report.append(row)
    (root/'solid_checks.json').write_text(json.dumps(report,indent=2))

