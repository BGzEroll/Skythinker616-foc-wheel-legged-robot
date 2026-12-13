import FreeCAD as App,Mesh,Part,numpy as np
from pathlib import Path
root=Path(__file__).parent
doc=App.openDocument(str(root/'source.FCStd'))
tool=Part.makeBox(6,2,1,App.Vector(12.3635,-17.80,25.35))
base=doc.Chassis.Shape
after=base.cut(tool)
report=[]
for o in doc.BodyFrame.Group:
    if o.TypeId!='Mesh::Feature' or not o.Name.startswith('MainBoard') or 'Ink' in o.Name or 'Copper' in o.Name:continue
    v,f=o.Mesh.Topology
    triangles=np.array([list(x) for x in v])[np.array(f)]
    lo,hi=triangles.min(axis=1),triangles.max(axis=1)
    for x in (-15.3635,15.3635):
        for y in (-19.5,19.5):
            cand=np.all((hi>[x-2.3,y-2.3,21])&(lo<[x+2.3,y+2.3,25.999]),axis=1)
            if not cand.any():continue
            hits=[]
            for shape in (base,after):
                n=0
                for t in triangles[cand]:
                    tri=Part.makePolygon([App.Vector(*p) for p in list(t)+[t[0]]])
                    if any(shape.isInside(pt.Point,1e-6,False) for pt in tri.Vertexes) or tri.common(shape).Length>1e-6:n+=1
                hits.append(n)
            report.append([o.Name,x,y,int(cand.sum()),hits])
print(report)
print('removed mm3',base.Volume-after.Volume)

