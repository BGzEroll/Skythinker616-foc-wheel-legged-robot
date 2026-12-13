function mdl=build_jump
% 保留前一版坡台和横梁，额外记录水平地面的法向接触力。
mdl='wheel_jump';
if bdIsLoaded(mdl)
    assert(strcmp(get_param(mdl,'Dirty'),'off'),'请先另存跳跃模型的手工修改')
    close_system(mdl,0)
end
copyfile('wheel_course.slx',[mdl '.slx'],'f')
load_system(mdl)
b=@(n)Simulink.ID.getHandle(sprintf('%s:%d',mdl,n));
leg=jump_profile;
set_param(mdl,'StopTime',num2str(leg(end,1)))
set_param([mdl '/LegHeight'],'VariableName',mat2str(leg,14))
set_param(b(30),'SenseNormalForceMagnitude','on')
sys=getfullname(b(112));
signal=add_block(getfullname(b(75)),[sys '/GroundForce'],'Position',[220 300 240 320],'Unit','N');
term=add_block('simulink/Sinks/Terminator',[sys '/ForceLog'],'Position',[335 300 355 320]);
s=get_param(b(30),'PortHandles');d=get_param(signal,'PortHandles');e=get_param(term,'PortHandles');
add_line(sys,s.RConn(2),d.LConn,'autorouting','on')
add_line(sys,d.Outport,e.Inport,'autorouting','on')
set_param(d.Outport,'DataLogging','on','DataLoggingNameMode','Custom','DataLoggingName','groundN')
for id=[152 174],close_system(b(id));end
open_system(mdl);set_param(mdl,'ZoomFactor','FitSystem');save_system(mdl)
end
