import FreeCAD as App, Mesh, Part, numpy as np
from pathlib import Path
root=Path(__file__).resolve().parent
doc=App.openDocument(str(root/'source.FCStd'))
f=(root/'mesh.log').open('w',encoding='utf8')
def log(*a):print(*a,file=f,flush=True)
parts=[]
for o in doc.BodyFrame.Group:
    if o.TypeId!='Part::Feature' or o.Name.startswith(('HipDriver','MainBoardTVS')):continue
    sh=o.Shape
    b=sh.optimalBoundingBox(False)
    parts.append((o.Name,sh,np.array([b.XMin,b.YMin,b.ZMin]),np.array([b.XMax,b.YMax,b.ZMax])))
for m in doc.BodyFrame.Group:
    if m.TypeId!='Mesh::Feature' or 'Ink' in m.Name or 'Copper' in m.Name:continue
    pts=np.unique(np.array([list(v.Vector) for v in m.Mesh.Points]),axis=0)
    log(m.Name,len(pts))
    for key,shape,lo,hi in parts:
        if key=='MainBoard':continue
        q=pts[np.all((pts>lo+.01)&(pts<hi-.01),axis=1)]
        for v in q[::max(1,len(q)//500)]:
            if shape.isInside(App.Vector(*v),.001,False):
                log('inside',key,v)
                break
log('DONE')
