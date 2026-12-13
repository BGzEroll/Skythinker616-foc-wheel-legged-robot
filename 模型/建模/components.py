import re
from mechanism import put,name
def kind(o):return o.Name.rstrip('0123456789')
def organize(doc):
    def get(base,i=0):return doc.getObject(name(base,i))
    def pack(parent,code,title,objects):
        g=parent.newObject('App::Part',code)
        g.Label=title
        g.Origin.Visibility=False
        for o in objects:put(g,o)
        return g
    def take(parent,key,txt,names,idx):
        return pack(parent,key,txt,[get(o,idx) for o in names.split()])
    body=doc.BodyFrame
    doc.Chassis.Label='一体底板'
    controller=pack(body,'Controller','主控板组件',[o for o in body.Group if o.Name.startswith('Main')])
    doc.MainBoard.Label='主控板基板'
    batt=pack(body,'Power','电池组件',[o for o in body.Group if kind(o) in ('Battery','BatteryBand','LabelGold','Cable','PowerPlug','BalanceBlack','BalanceRed','Balance')])
    doc.Battery.Label='电池组'
    doc.Cable.Label='电源正线'
    doc.Cable001.Label='电源负线'
    for i,title in enumerate(['左前','左后','右前','右后']):
        u,l=get('Upper',i),get('Lower',i)
        motor=take(body,'JointMotor',title+'关节电机固定部','HipBase HipStator HipShaft HipSensor HipCore',i)
        pcb=take(motor,'JointPCB',title+'关节驱动板','HipDriver HipDriverMetal HipDriverGold HipDriverWhite HipDriverChip HipDriverCeramic HipDriverCopper HipDriverInk HipDriverTVS',i)
        get('HipCore',i).Label=title+'定子座'
        get('HipDriver',i).Label=title+'驱动板基板'
        get('HipBell',i).Label=title+'转子外壳'
        take(u,'RotorSet',title+'关节电机转动部','HipRotor HipRim HipBell',i)
        get('Thigh',i).Label=title+'大腿杆'
        get('HipCaps',i).Label=title+'法兰紧固件'
        get('Shin',i).Label=title+'小腿杆'
        j=i+i//2
        take(l,'Knee',title+'膝轴组件','Bolt Nut Bearing',j)
        for key,label in [('Bolt','膝轴螺栓'),('Nut','膝轴螺母'),('Bearing','膝轴轴承')]:
            get(key,j).Label=title+label
    for i,side in enumerate(['左','右']):
        w,c,ax=get('Wheel',i),get('Carrier',i),get('Axle',i)
        c.Label=side+'轮驱动组件'
        ax.Label=side+'轮端铰轴组件'
        take(c,'WheelFixed',side+'轮电机固定部','WheelMotor WheelBearing WheelCore YellowRing',i)
        take(c,'WheelPCB',side+'轮驱动板','WheelDriver Sensor WheelIc WheelPins WheelSocket WheelSmd',i)
        take(c,'WheelMount',side+'轮安装铜柱','InnerPosts OuterPosts',i)
        take(w,'WheelRotating',side+'轮电机转动部','WheelRotor WheelShaft MagnetSeat RadialMagnet WheelMagnets',i)
        get('WheelMotor',i).Label=side+'轮电机端盖'
        get('WheelDriver',i).Label=side+'轮驱动基板'
        get('Hub',i).Label=side+'轮毂'
        get('Tyre',i).Label=side+'轮胎'
        for key,label in [('Bolt','轮轴螺栓'),('Nut','轮轴螺母'),('Bearing','轮轴轴承')]:
            get(key,3*i+2).Label=side+label
        for key in 'WheelRotor WheelShaft MagnetSeat RadialMagnet WheelMagnets WheelBearing WheelCore YellowRing Sensor WheelIc WheelPins WheelSocket WheelSmd InnerPosts OuterPosts'.split():
            o=get(key,i)
            o.Label=side+'轮'+re.sub(r' · .*|00[1-9]$','',o.Label).replace('示意','').replace('轮端','')
    for o in doc.Objects:
        if o.TypeId=='App::Part' or o.Name=='Assembly':
            o.Origin.ViewObject.ShowInTree=False
    doc.recompute()
