function mdl=build_robot
% 仅在原作者 sys_sim 的副本内变更，块 SID 对应 R2022b 工程。
p=real_params; mdl='wheel_legged';
if bdIsLoaded(mdl)
    assert(strcmp(get_param(mdl,'Dirty'),'off'),'请先保存对 wheel_legged 的编辑')
    close_system(mdl,0)
end
copyfile('sys_sim.slx',[mdl '.slx'],'f'); load_system(mdl)
b=@(sid) Simulink.ID.getHandle(sprintf('%s:%d',mdl,sid));
v=@(x)mat2str(x,14);
set_param(mdl,'SimMechanicsOpenEditorOnUpdate','on','ReturnWorkspaceOutputs','on',...
    'LimitDataPoints','off','SignalLogging','on','StopTime','5','MaxStep','0.001','RelTol','1e-4','SimscapeLogType','all','SimscapeLogLimitData','off');
set_param(b(23),'BrickDimensions','[1.3 0.05 0.28]')
set_param(b(31),'BrickDimensions','[0.10 0.046 0.105]','GraphicDiffuseColor','[.18 .27 .38]');
set_param(b(32),'CylinderRadius',v(p.r),'CylinderLength',v(p.tyreWidth),'GraphicDiffuseColor','[.11 .12 .16]');
set_param(b(78),'TranslationStandardOffset','0');
for i=[37 38],set_param(b(i),'TranslationStandardOffset',v(p.h));end
for i=[41 49],set_param(b(i),'L',v(p.a));end
for i=[57 63],set_param(b(i),'L',v(p.b));end
for j=1:6
    set_param(b(p.sid(j)),'InertiaType','Custom','Mass',v(p.m(j)),...
        'CenterOfMass',v(p.com(j,:)),'MomentsOfInertia',v(p.J(j,:)),'ProductsOfInertia',v(p.products(j,:)));
end
% 轮电机定子随前小腿。保留 69 号两小腿连接转轴。
port=@(i)get_param(b(i),'PortHandles');
motor=port(121); front=port(57);
delete_line(get_param(motor.LConn(1),'Line'))
add_line(getfullname(b(112)),front.RConn(1),motor.LConn(1),'autorouting','on')
tilt=2;
set_param(b(35),'PositionTargetValue',v(tilt))
set_param(b(47),'PositionTargetValue',v(-p.flex))
set_param(b(48),'PositionTargetValue',v(180+p.flex))
set_param(b(55),'PositionTargetValue',v(p.shin-180+p.flex))
set_param(b(36),'TranslationStandardOffset',v(.025+p.r+p.L*cosd(tilt)-1e-5))
set_param(b(136),'Value',v(p.L))
% 用作者已有的两阶跃及加法器产生启停指令。
set_param(b(158),'Time','1','After','0.2')
set_param(b(161),'Time','3','After','-0.2')
line=get_param(b(173),'LineHandles'); delete_line(line.Outport)
delete_block(b(173))
add_line(mdl,'Sum1/1','Sum2/2','autorouting','on')
add_line(mdl,'Sum1/1','Scope2/2','autorouting','on')
% 左右合并，限制均为两侧总扭矩的仿真假设。
for i=[128 129],set_param(b(i),'UpperLimit','0.44','LowerLimit','-0.44');end
set_param(b(156),'UpperLimit','0.08','LowerLimit','-0.08')
set_param(b(134),'P','400','I','400','D','16','InitialConditionForIntegrator',v((p.m(1)+p.mp*p.ratio)*9.80665))
K=balance_gain(p,p.L);
ch=sfroot().find('-isa','Stateflow.EMChart','Path',getfullname(b(142)));
ch.Script=sprintf('function K = fcn(L0)\nK=%s;\nend',v(K));
for i=[145 171]
    lines=get_param(b(i),'LineHandles');
    delete_line(lines.Outport)
end
for i=[153 155],delete_block(b(i));end
% 去除原工程的零时延传输块。
delete_block(b(171));
add_line(mdl,'Mux/1',[get_param(b(169),'Name') '/1'],'autorouting','on')
names={'phi','x','length','theta','qRear','qFront','hipFront','hipRear','wheel','target'};
for j=1:numel(names)
    ids=[112 112 112 112 112 112 128 129 156 160];
    ph=get_param(b(ids(j)),'PortHandles');port=j;if j>6,port=1;end
    set_param(ph.Outport(port),'DataLogging','on','DataLoggingNameMode','Custom','DataLoggingName',names{j});
end
open_system(mdl);set_param(mdl,'ZoomFactor','FitSystem');save_system(mdl)
end
