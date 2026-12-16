"""FreeCAD Assembly。用双侧平面五杆加独立车轮替换单参数联动。"""
import FreeCAD as App, JointObject
import Part
V=App.Vector
P=App.Placement
R=App.Rotation
def name(base,index):
    return base+(('%03d'%index) if index else '')
def put(parent,o):
    world=o.getGlobalPlacement()
    old=o.getParentGeoFeatureGroup()
    if old:old.removeObject(o)
    parent.addObject(o)
    o.Placement=parent.getGlobalPlacement().inverse()*world
def pivot(p,newbase):
    # 用膝部和轮端作移动件坐标原点，使平动拖拽可驱动闭环。
    old=p.Placement
    p.Placement=P(newbase,old.Rotation)
    for o in p.Group:o.Placement=p.Placement.inverse()*old*o.Placement

def install(doc):
    doc.Pose.Flex=33
    doc.recompute()
    doc.Label='轮腿车'
    for p in doc.Objects:
        if p.TypeId=='App::Part':p.setExpression('Placement',None)
    doc.removeObject('Pose')
    # 顶面右前柱，按主板底面的焊脚网格做局部避空。原柱与板的位置不动。
    tool=Part.makeBox(6,2,1,V(12.3635,-17.80,25.35))
    doc.Chassis.Shape=doc.Chassis.Shape.cut(tool)
    asm=doc.addObject("Assembly::AssemblyObject","Assembly")
    asm.Label="轮腿车总装"
    asm.Origin.Visibility=False
    joints=asm.newObject("Assembly::JointGroup","Joints")
    joints.Label="运动约束"
    body=doc.BodyFrame
    put(asm,body)
    body.Label="车身"
    ground=joints.newObject("App::FeaturePython","GroundedJoint")
    JointObject.GroundedJoint(ground,body)
    JointObject.ViewProviderGroundedJoint(ground.ViewObject)
    ground.Label="车身固定"
    ground.Visibility=False
    def hinge(label,p,q,center,kind=1):
        h=joints.newObject("App::FeaturePython","Joint")
        JointObject.Joint(h,kind)
        JointObject.ViewProviderJoint(h.ViewObject)
        h.Detach1=h.Detach2=True
        h.Reference1=(p,["",""])
        h.Reference2=(q,["",""])
        frame=P(center,R(V(1,0,0),-90))
        h.Placement1=p.Placement.inverse()*frame
        h.Placement2=q.Placement.inverse()*frame
        h.Label=label
        h.Visibility=False
        return h
    for i,prefix in enumerate(('左','右')):
        get=lambda base,n:doc.getObject(name(base,n))
        uf,ub,lf,lb=[get(s,2*i+j) for s in ('Upper','Lower') for j in (0,1)]
        w=get('Wheel',i)
        for part,title in zip((uf,lf,ub,lb,w),('前大腿','前小腿','后大腿','后小腿','车轮')):
            put(asm,part)
            part.Label=prefix+title
        put(lf,get('Carrier',i))
        put(lb,get('Axle',i))
        y=1-2*i
        wc=w.Placement.Base
        # 轮轴原点跟随轮胎中面，轮毂转轴约束仍取电机输出面。
        mid=get('Tyre',i).Shape.optimalBoundingBox(False).Center.y
        pivot(w,wc+V(0,mid,0))
        # 后膝球副和两小腿间的圆柱副一起消去冗余方程。
        # 连杆的其它轴向和倾斜自由度已由闭环的三个转动副限定。
        for side,u,l in [('前',uf,lf),('后',ub,lb)]:
            hip=u.Placement.Base
            knee=l.Placement.Base
            pivot(u,knee+V(0,(60.3 if side=='前' else 66.3)*y,0))
            pivot(l,wc+V(0,(66.35 if side=='前' else 60.25)*y,0))
            hinge(prefix+side+'髋关节',body,u,hip+V(0,57.8*y,0))
            hinge(prefix+side+'膝关节',u,l,knee+V(0,(67 if side=='前' else 59)*y,0),1 if side=='前' else 4)
        hinge(prefix+'小腿连接轴',lf,lb,wc+V(0,63.3*y,0),2)
        hinge(prefix+'轮毂转轴',lf,w,wc+V(0,98.45*y,0))
    joints.Visibility=False
    doc.recompute()
    return asm
def gaps(asm):
    err=[]
    for h in asm.Document.Joints.Group:
        if not hasattr(h,'Reference1'):continue
        a=h.Reference1[0].Placement*h.Placement1
        b=h.Reference2[0].Placement*h.Placement2
        err.append(((a.Base-b.Base).Length,(a.Rotation.multVec(V(0,0,1))-b.Rotation.multVec(V(0,0,1))).Length))
    return [max(c) for c in zip(*err)]
