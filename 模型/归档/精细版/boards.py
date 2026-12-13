"""从立创 EDA 专业版导出的分层 STEP 与标准版元件库生成彩色装配数据。"""
import FreeCAD as App
import gzip, json, zipfile
from collections import defaultdict
from functools import lru_cache
import numpy as np
import Part, Mesh, MeshPart
from pathlib import Path

root=Path(__file__).resolve().parent
library=zipfile.ZipFile(root/'pcb/models.zip')
cache=root/'cache'
cache.mkdir(exist_ok=True)

@lru_cache(None)
def readobj(uid):
    raw=library.read(uid)
    if raw[:2]==b'\x1f\x8b':
        raw=gzip.decompress(raw)
    pts=[]
    faces=defaultdict(list)
    colors={}
    for line in raw.decode().splitlines():
        a=line.split()
        if not a: continue
        if a[0]=='v': pts.append(list(map(float,a[1:4])))
        elif a[0]=='newmtl': key=a[1]
        elif a[0]=='Kd': colors[key]=tuple(map(float,a[1:4]))
        elif a[0]=='usemtl': material=a[1]
        elif a[0]=='f':
            ids=[int(t.split('/')[0])-1 for t in a[1:]]
            for i in range(1,len(ids)-1):
                faces[material].append([ids[0],ids[i],ids[i+1]])
    return np.array(pts),[(colors[k],np.array(f)) for k,f in faces.items()]

def make(name):
    sh=Part.read(str(root/'pcb'/(name+'-layers.step')))
    solid=sh.Solids[0]
    assert solid.isValid() and abs(solid.BoundBox.ZLength-1.6)<.001
    solid.exportBrep(str(cache/(name+'.brp')))
    print(name,solid.optimalBoundingBox(),flush=True)
    out={}
    for title,zs,col in [('Copper',[-.01,1.61],'22785A'),('Ink',[-.02,1.62],'F9F5D9')]:
        faces=[f for f in sh.Faces if round(f.CenterOfMass.z,2) in zs]
        m=MeshPart.meshFromShape(Shape=Part.makeCompound(faces),LinearDeflection=.035,AngularDeflection=.22,Relative=False)
        m.write(str(cache/(name+title+'.stl')))
        out[title]=col
    baskets=defaultdict(list)
    bounds={}
    for n,p,side,a in json.loads(library.read(name+'.json')):
        if not a:continue
        v,groups=readobj(a['uuid'])
        x,y=map(float,a['c_origin'].split(','))
        angle=np.radians(float(a['c_rotation'].split(',')[2]))
        ca,sa=np.cos(angle),np.sin(angle)
        # 标准版坐标以元件平面包围盒中心为基准，顶、底层均使用各自视角。
        local=v.copy()
        local[:,:2]-=(v[:,:2].min(0)+v[:,:2].max(0))/2
        local[:,2]-=v[:,2].min()
        local[:,2]+=float(a['z'])*.254
        if side=='2': local[:,[0,2]]*=-1
        else: local[:,2]+=1.6
        local[:,:2]=local[:,:2]@np.array([[ca,sa],[-sa,ca]])+[(x-4020)*.254,(3448-y)*.254]
        bounds[n]=[p,a['uuid'],side,*np.round(local.min(0),4).tolist(),*np.round(local.max(0),4).tolist()]
        for (r,g,b),ids in groups:
            if n in ('J1','J2'):k='Header'
            elif r-b>.22 and r>.68:k='Gold'
            elif r>.93:k='White'
            elif r>.56:k='Metal'
            elif r>.35:k='Ceramic'
            else:k='Chip'
            baskets[k].append(local[ids])
    for k,arr in baskets.items():
        m=Mesh.Mesh(np.concatenate(arr).reshape(-1,3).tolist())
        if k=="White" and name=="FOCNANO": m.removeNonManifolds()
        m.write(str(cache/(name+k+'.stl')))
        print(k,m.CountFacets,flush=True)
        out[k]=dict(Gold='F8B133',White='F4F3ED',Metal='B9C4CC',Ceramic='A08469',Chip='242630',Header='BF9747')[k]
    (root/'pcb'/(name+'-mount.json')).write_text(json.dumps(bounds,ensure_ascii=False,indent=1),encoding='utf8')
    (cache/(name+'.json')).write_text(json.dumps(out))
    print(name,len(bounds),'models',flush=True)

if __name__=='__main__':
    for key in ('WROOM','FOCNANO'):make(key)
