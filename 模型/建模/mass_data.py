"""例程以 g、mm、g·mm² 计算。各级惯量均绕质心，方向与本级坐标轴一致。"""
import csv
import FreeCAD as App
import numpy as np
from mechanism import name
from components import kind
axes=('xx','xy','xz','yy','yz','zz')
idx=np.triu_indices(3)
def combine(rows):
    m=sum(row[0] for row in rows)
    if not m:return (0.,np.zeros(3),np.zeros((3,3)))
    c=sum(mi*pt for mi,pt,_ in rows)/m
    J=np.zeros((3,3))
    for mi,pt,ji in rows:
        v=pt-c
        J+=ji+mi*(np.eye(3)*(v@v)-np.outer(v,v))
    return m,c,J
def mat(rot):return np.array(rot.toMatrix().A).reshape(4,4)[:3,:3]
def transform(row,pl):
    m,c,J=row
    t=mat(pl.Rotation)
    return m,t@c+np.array(list(pl.Base)),t@J@t.T
def solid(o,m):
    s=o.Shape.copy()
    s.Placement=App.Placement()
    vol=sum(i.Volume for i in s.Solids)
    return combine([(m*i.Volume/vol,np.array(list(i.CenterOfMass)),m/vol*np.array(i.MatrixOfInertia.A).reshape(4,4)[:3,:3]) for i in s.Solids])
def put(o,key,typ,value,desc,group='质量与质心'):
    o.addProperty('App::Property'+typ,key,group,desc)
    setattr(o,key,value)
    o.setEditorMode(key,1)
def annotate(o,row,note):
    m,c,J=row
    if 'Mass_g' in o.PropertiesList:o.removeProperty('Mass_g')
    if 'SourceNote' in o.PropertiesList:o.removeProperty('SourceNote')
    if 'RotorJ' in o.PropertiesList:o.removeProperty('RotorJ')
    put(o,'Mass_g','Float',float(m),'质量 g。上级已汇总下级，不跨层求和')
    put(o,'Basis','String',note,'称量依据、分摊或忽略说明')
    if m==0:return
    put(o,'Center_mm','Vector',App.Vector(*c),'相对本对象局部原点的质心坐标，单位 mm')
    for key,val in zip(axes,J[idx]):
        put(o,'I'+key+'_gmm2','Float',float(val),'质心惯量张量 I'+key+'，单位 g·mm²，乘 1e-9 换算 kg·m²','质心惯量 · g mm²')
    if o.TypeId=='App::Part':
        put(o,'ReferencePose','Placement',o.Placement,'初始姿态。用于复位装配','装配')
def calculate(doc,root):
    allocation={}
    for k,n,parts,m in [('关节',4,'HipBase HipStator HipShaft HipSensor HipRotor HipRim HipBell HipCore',112.2),
                        ('轮端',2,'WheelMotor WheelRotor WheelShaft MagnetSeat RadialMagnet WheelBearing WheelCore WheelMagnets',43)]:
        for j in range(n):
            unit=[doc.getObject(name(key,j)) for key in parts.split()]
            V=sum(o.Shape.Volume for o in unit)
            for o in unit:allocation[o.Name]=(m*o.Shape.Volume/V,k+'电机整颗实测 %g g，按体积分配，内部构造近似'%m)
    table=[];weights=[]
    def walk(obj,path):
        path=path+[obj.Label]
        key=kind(obj)
        if obj.TypeId in ('Assembly::AssemblyObject','App::Part'):
            rows=[]
            for child in obj.Group:
                if child.TypeId in ('App::Part','Part::Feature','Mesh::Feature'):
                    rows.append(transform(walk(child,path),child.Placement))
            row=combine(rows)
            note='下级质量汇总，惯量为形状估算'
            if obj==doc.Assembly:note='33° 参考姿态，整车未称重。拖动后请用质量复核宏读取当前值'
            elif key in ('JointMotor','RotorSet'):note='电机实测 112.2 g 按体积分摊，驱动板另加' if key=='JointMotor' else '关节电机转动部分摊值，不等于实测转子质量'
            elif key=='WheelMount':note='铜柱未单独称重，不另计质量'
            elif key=='WheelRotating':note='含轮电机转动部分摊质量，转子惯量未实测'
        else:
            if obj.Name in allocation:m,note=allocation[obj.Name]
            else:
                m=getattr(obj,'Mass_g',0.)
                if m:
                    note={'MainBoard':'底板含主板 53.1 g 减底板 34.9 g，含元件，按板体均布',
                          'Battery':'电池含自带线束实测，外形与放置位置暂估',
                          'Chassis':'实测 34.9 g。右前柱顶按主控板背面焊脚避空，待核实',
                          'Tyre':'装胎 35.9 g 减裸轮毂 15.0 g，按橡胶形状均布',
                          'HipDriver':'单板实测，含元件，按板体均布',
                          'WheelDriver':'按驱动板单重计，板形参考照片，含元件'}.get(key,'单件实测，按几何均布')
                elif key in ('InnerPosts','OuterPosts','YellowRing'):note='未单独称量，未额外计重'
                elif key in ('MainScrews','HipCaps'):note='小紧固件忽略质量'
                else:note='细节件，质量并入所属组件'
            row=solid(obj,m) if m else combine([])
            if m:weights.append(obj.Name)
        annotate(obj,row,note)
        m,c,J=row
        if m:
            w=transform(row,obj.getGlobalPlacement())
            table.append([len(path),'/'.join(path),obj.Name,m,*c,*J[idx],*w[1],*(w[2][idx]*1e-9),note])
        return row
    summary=walk(doc.Assembly,[])
    assert abs(summary[0]-912.5)<1e-6
    with (root/'质量与惯量.csv').open('w',encoding='utf-8-sig',newline='') as f:
        wr=csv.writer(f)
        wr.writerow(['层级','路径','内部名称','质量_g',*['局部质心_'+i+'_mm' for i in 'xyz'],*['局部I'+i+'_g_mm2' for i in axes],
            *['参考姿态全局质心_'+i+'_mm' for i in 'xyz'],*['参考姿态全局I'+i+'_kg_m2' for i in axes],'依据'])
        wr.writerows(sorted(table,key=lambda r:r[0]))
    return summary,len(weights)

