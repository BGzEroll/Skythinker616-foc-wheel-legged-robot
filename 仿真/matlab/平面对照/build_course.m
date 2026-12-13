function mdl=build_course
% 用已保存的基础车创建独立障碍模型。
c=course_spec; p=real_params; mdl='wheel_course';
if bdIsLoaded(mdl)
    assert(strcmp(get_param(mdl,'Dirty'),'off'),'请先另存障碍模型的手工修改')
    close_system(mdl,0)
end
copyfile('wheel_legged.slx',[mdl '.slx'],'f')
load_system(mdl)
b=@(i) Simulink.ID.getHandle(sprintf('%s:%d',mdl,i));
ph=@(h)get_param(h,'PortHandles');
v=@(a) mat2str(a,14);
set_param(mdl,'StopTime',v(c.stop))
set_param(b(23),'BrickDimensions','[1.9 0.05 0.28]')
set_param(b(35),'PositionTargetValue','0')
set_param(b(36),'TranslationStandardOffset',v(.025+p.r+p.L-1e-5))
% 两个连续插值的工作区源，数值随模型保存。
% 已知路面前馈，按求解得到的轮轴位置收腿，补偿地面升高。
add_block('simulink/Math Operations/Sum',[mdl '/RideHeight'],...
    'Inputs','|+-','Position',[-351 100 -331 120]);
add_block('simulink/Lookup Tables/1-D Lookup Table',[mdl '/GroundHeight'],...
    'BreakpointsForDimension1',v([-.95 c.road(:,1)' .95]),...
    'Table',v([0 c.road(:,2)' 0]),'Position',[-470 192 -385 226]);
srcPort=ph(b(112));lookup=ph([mdl '/GroundHeight']);
add_line(mdl,srcPort.Outport(2),lookup.Inport,'autorouting','on')
add_line(mdl,'GroundHeight/1','RideHeight/2','autorouting','on')
for j=1:2
    if j==1
        id=136; dest='RideHeight/1'; name='LegHeight'; data=c.leg;
    else
        id=158; dest='Sum1/1'; name='Velocity'; data=c.speed;
        set_param(b(161),'After','0')
    end
    line=get_param(b(id),'LineHandles');delete_line(line.Outport)
    pos=get_param(b(id),'Position');d=get_param(b(id),'Orientation');
    delete_block(b(id))
    if j==1,pos(1)=pos(1)-125;pos(3)=pos(3)-63;else,pos(3)=pos(3)+62;end
    src=add_block('simulink/Sources/From Workspace',[mdl '/' name],...
        'Position',pos,'Orientation',d,'VariableName',v(data),'Interpolate','on','SampleTime','0');
    add_line(mdl,[name '/1'],dest,'autorouting','on')
    if j==1
        add_line(mdl,'RideHeight/1','Sum/1','autorouting','on')
        h=ph([mdl '/RideHeight']);set_param(h.Outport,'DataLogging','on','DataLoggingNameMode','Custom','DataLoggingName','legTarget')
    end
end
sys=getfullname(b(112)); world=ph(b(25)); wheel=ph(b(32));
for j=1:3
    ab=c.road(j:j+1,:); delta=diff(ab);
    ang=atan2d(delta(2),delta(1)); depth=.018;
    center=mean(ab,1)+depth/2*[sind(ang) -cosd(ang)];
    obj=brick(j,center,0,[norm(delta) depth .28],ang,[.82 .40 .09]);
    fc=add_block(getfullname(b(30)),sprintf('%s/RoadContact%d',sys,j),...
        'Position',[410 275+85*j 450 315+85*j],'Orientation','right');
    ports=ph(fc); geom=ph(obj);
    add_line(sys,geom.LConn(2),ports.LConn(1),'autorouting','on')
    add_line(sys,wheel.LConn(1),ports.RConn(1),'autorouting','on')
end
% 横梁不施加接触力，另用 CAD 运动包络判断净空。
brick(4,[c.gate c.clearance+.008],0,[c.width .016 .28],0,[.95 .67 .12]);
for s=[-1 1]
    brick(5+(s+1)/2,[c.gate c.clearance/2],s*.13,[.018 c.clearance .012],0,[.1 .25 .34]);
end
open_system(mdl);set_param(mdl,'ZoomFactor','FitSystem');save_system(mdl)
    function obj=brick(idx,center,z,dims,angle,col)
        y=275+85*idx; x=105;
        if idx>3,x=635;y=y-255;end
        rt=add_block(getfullname(b(36)),sprintf('%s/Offset%d',sys,idx),...
            'Position',[x y x+40 y+40],'TranslationMethod','Cartesian',...
            'TranslationCartesianOffset',v([center+[0 .025] z]),...
            'RotationMethod','StandardAxis','RotationStandardAxis','+Z','RotationAngle',v(angle));
        obj=add_block(getfullname(b(23)),sprintf('%s/Track%d',sys,idx),...
            'Position',[x+145 y x+185 y+40],'BrickDimensions',v(dims),'GraphicDiffuseColor',v(col));
        a=ph(rt);dport=ph(obj);
        add_line(sys,world.RConn(1),a.LConn(1),'autorouting','on')
        add_line(sys,a.RConn(1),dport.RConn(1),'autorouting','on')
    end
end
