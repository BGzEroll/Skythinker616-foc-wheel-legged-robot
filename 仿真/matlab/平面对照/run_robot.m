function T=run_robot(mdl,step,tag)
% 在桌面保留控制框图和 Multibody Explorer。物理模型的 Y 轴向上。
robot_view(mdl)
for id=[152 174],close_system(Simulink.ID.getHandle(sprintf('%s:%d',mdl,id)));end
b=@(n)Simulink.ID.getHandle(sprintf('%s:%d',mdl,n));
jump=strcmp(mdl,'wheel_jump');
course=jump || strcmp(mdl,'wheel_course');
drawnow
fprintf('运行 %s，最大步长 %g s\n',tag,step)
tag=fullfile(fileparts(fileparts(mfilename('fullpath'))),'结果','平面',tag);
out=sim(mdl,'MaxStep',num2str(step,12));
fprintf('求解采样点 %d\n',numel(out.tout))
duration=str2double(get_param(mdl,'StopTime'));
t=(0:0.005:duration)';
assert(out.tout(end)>=duration-1e-8)
T=table(t);
if course
    s=out.logsout.get('legTarget').Values;
    T.legTarget=sample(s.Time,s.Data,t);
end
for key=["x","length","phi","theta","qFront","qRear","hipFront","hipRear","wheel","target"]
    s=out.logsout.get(char(key)).Values;
    T.(key)=sample(s.Time,s.Data,t);
end
node=@(n)simscape.logging.findNode(out.simlog,getfullname(b(n)));
base=node(34);
T.bodySpeed=signal(base.Px.v.series,'m/s',t);
T.bodyY=signal(base.Py.p.series,'m',t)+str2double(get_param(b(36),'TranslationStandardOffset'))-.025;
T.axleY=T.bodyY-T.length.*cos(T.theta);
joint=@(n)signal(node(n).Rz.q.series,'rad',t);
T.frontAngle=T.phi-T.qFront;
T.rearAngle=T.phi-T.qRear;
T.frontLower=T.frontAngle+joint(55);
T.rearLower=T.rearAngle+joint(56);
T.wheelAngle=T.frontLower+joint(121);
T.speed=gradient(T.x,.005);
T.pitchDeg=rad2deg(T.phi);
T.travel=T.x-T.x(1);
p=real_params;
% 验证轮轴到髋中点的实际位移，传感器从轮轴指向髋部。
T.bodyX=signal(base.Px.p.series,'m',t);
err=[];
for side=[1 -1]
    if side>0,a=T.frontAngle;c=T.frontLower;else,a=T.rearAngle;c=T.rearLower;end
    xx=T.bodyX+side*p.h*cos(T.phi)+p.a*cos(a)+p.b*cos(c);
    yy=T.bodyY+side*p.h*sin(T.phi)+p.a*sin(a)+p.b*sin(c);
    err=[err hypot(xx-T.x,yy-T.axleY)];
end
T.closure=max(err,[],2);
assert(all(isfinite(T{:,:}),'all'))
disp(T(1:200:end,{'t','pitchDeg','travel','speed','length','axleY','closure'}))
fprintf('最大闭环残差 %.4g m，最大俯仰 %.4g deg\n',max(T.closure),max(abs(T.pitchDeg)))
if jump
    rawN=out.logsout.get('groundN').Values;
    T.groundN=sample(rawN.Time,rawN.Data,t);
    % 跳跃段在起点水平地面，坡台处不使用该间隙。
    T.gap=T.axleY-p.r;
    T.gap(T.t<10)=NaN;
    M=jump_metrics(T,rawN);
    writetable(M,[tag '_metrics.csv'])
end
if course
    T.gateGap=gate_clearance(T);
    for leg={T.t<5.5,T.t>=5.5 & T.t<10}
        q=leg{1};
        fprintf('过梁最小净空 %.3f mm，最高轮轴 %.3f mm\n',1e3*min(T.gateGap(q)),1e3*max(T.axleY(q)))
    end
end
writetable(T,[tag '.csv'])
save([tag '.mat'],'T','p')
if jump,save([tag '.mat'],'rawN','-append');end
end

function x=signal(s,units,t)
x=sample(s.time,s.values(units),t);
end

function x=sample(time,data,t)
[ts,idx]=unique(time,'last');
assert(ts(1)<=t(1)+1e-9 && ts(end)>=t(end)-1e-9,'日志未覆盖仿真区间，起止为 %.12g 到 %.12g',ts(1),ts(end))
x=interp1(ts,double(data(idx)),min(max(t,ts(1)),ts(end)),'linear');
end
