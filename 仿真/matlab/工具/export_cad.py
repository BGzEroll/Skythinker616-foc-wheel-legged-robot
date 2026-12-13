"""用 Win10 的 FreeCAD Python 从已保存的 33° 总装提取着色三角网格。"""
import FreeCAD as App
import pathlib
import json, struct
import Part, Mesh, MeshPart
import numpy as np

import sys
project=pathlib.Path(__file__).resolve().parents[1]
base=project/'输入'
src=pathlib.Path(sys.argv[1]) if len(sys.argv)>1 else project.parents[1]/'模型'/'轮腿车.FCStd'
doc=App.openDocument(str(src))
colors=json.loads((base/'colors.json').read_text())
# 与 Simscape 六个刚体共用分组，电机转动部随对应连杆或轮毂运动。
groups=[['BodyFrame'],['Upper','Upper002'],['Upper001','Upper003'],
        ['Lower','Lower002'],['Lower001','Lower003'],['Wheel','Wheel001']]

def geometry(g, parent):
    frame=parent*g.Placement
    for o in g.Group:
        if o.TypeId=='App::Part':
            yield from geometry(o,frame)
        elif o.TypeId in ('Part::Feature','Mesh::Feature'):
            yield o,frame

assert {o.Name for o in doc.Assembly.Group if o.TypeId=='App::Part'}==set(sum(groups,[]))
assert abs(doc.Wheel.Placement.Base.z-32.5)<1e-5, '请先恢复 33° 参考站姿'
units=['BodyFrame','Upper','Upper001','Lower','Lower001','Wheel',
       'Upper002','Upper003','Lower002','Lower003','Wheel001']
def export(stream,groups):
    for names in groups:
        V,F,C=[],[],[]
        offset=0
        for name in names:
            g=doc.getObject(name)
            for o,parent in geometry(g,doc.Assembly.Placement):
                if o.TypeId=='Part::Feature':
                    mesh=MeshPart.meshFromShape(Shape=o.Shape, LinearDeflection=0.16,
                          AngularDeflection=0.38,Relative=False)
                else:
                    # 回放省略铜箔、丝印与细小器件网格。质量仍取完整 CAD 汇总。
                    if not (o.Name=='MainBoard' or o.Name.startswith('HipDriver') and not o.Name[9:].strip('0123456789')): continue
                    mesh=o.Mesh
                vert,tri=mesh.Topology
                if not tri: continue
                if len(tri)>25000: print(o.Name,len(tri))
                A=np.array(parent.toMatrix().A).reshape(4,4)
                V.append((np.array([list(pt) for pt in vert])@A[:3,:3].T+A[:3,3])/1000)
                F.append(np.array(tri)+offset+1)
                C.append(np.tile(list(bytes.fromhex(colors[o.Name])),(len(tri),1)))
                offset+=len(vert)
        v=np.vstack(V);f=np.vstack(F);c=np.vstack(C)
        print(names[0],len(v),len(f),np.round(v.min(0),4),np.round(v.max(0),4))
        stream.write(struct.pack('<II',len(v),len(f)))
        v.astype('<f4').tofile(stream); f.astype('<u4').tofile(stream); c.astype('u1').tofile(stream)

with (base/'spatial_mesh.bin').open('wb') as stream:
    export(stream,[[o] for o in units])
with (base/'cad_mesh.bin').open('wb') as stream:
    export(stream,groups)
