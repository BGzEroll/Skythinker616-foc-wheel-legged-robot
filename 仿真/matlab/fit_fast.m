function [m,trace]=fit_fast(dataset)
% v1.2.0 重新用阶跃辨识，以扫频段和单独巡航数据验证。
if nargin==0,dataset="fast";end
p=spatial_params;
m=wheel_config(struct); m.pll=360;
folder=fullfile(fileparts(mfilename('fullpath')),'输入','轮速');
names=["L" "R"];
if dataset=="bus" || dataset=="fine"
    % 大阶跃以正转辨识，用反向全段（含单帧脉冲）验证。
    m.maxU=floor(1600/sqrt(3)); m.maxI=m.maxU; m.maxRef=40;
    if dataset=="fine",m=fine_params(m);end
    split=1750;
else
    split=1500;
end
P=pll_transition(m.pll,m.h);
for i=1:2
    d=readmatrix(fullfile(folder,dataset+names(i)+".csv"));
    % 第一帧对齐 FreeRTOS 时钟，后续才是固定周期。
    assert(size(d,1)==3500 && all(abs(diff(d(2:end,1))-2000)<50) && all(d(2:end,7)==129))
    ref=d(:,2)/100; feedback=d(:,4)/100;
    train=1:split; check=split+1:3500;
    singleWheel=m;
    if dataset=="fine"
        singleWheel.kp=m.kp(i); singleWheel.ki=m.ki(i);
    end
    loss=@(par) mean((simulate(singleWheel,P,par,ref(train))-feedback(train)).^2);
    if dataset=="fine"
        % 闭环静差很小，直接用正转稳态输出辨识速度项与摩擦，再拟合动态增益。
        ix=(1:50)'+[150 300 450 700];
        w=mean(feedback(ix))';
        u=mean(reshape(d(ix(:),6),size(ix)))';
        passive=[w tanh(w/.18)]\u;
        g=fminbnd(@(g) loss([g passive']),1,6);
        par=[g passive'];
    else
        par=exp(fminsearch(@(x) loss(exp(x)),log([3 2.5 16/i]),optimset('TolX',1e-5)));
    end
    model=simulate(singleWheel,P,par,ref);
    m.gain(i,1)=p.J(2,2,6)*par(1);
    m.drag(i,1)=par(2); m.friction(i,1)=par(3);
    m.rmse(i,1)=sqrt(mean((model(check)-feedback(check)).^2));
    trace(i)=struct('t',d(:,1)*1e-6,'ref',ref,'speed',feedback,'model',model,'duty',d(:,6));
    fprintf('%s 增益 %.5f 速度项 %.5f 摩擦项 %.5f 拟合/验证 RMSE %.4f / %.4f rad/s\n',...
        names(i),par,sqrt(loss(par)),m.rmse(i))
end
end

function y=simulate(m,P,par,ref)
a=exp(-m.h/m.electrical); b=(1-a)*m.electrical/m.h;
v=0; w=0; da=0; I=0; c=0; y=zeros(size(ref));
for i=1:numel(ref)
    y(i)=w;
    for j=1:2
        [I,u]=wheel_pi(m,I,ref(i)-w);
        avg=b*c+(1-b)*u; c=a*c+(1-a)*u;
        dv=m.h*par(1)*(avg-par(2)*v-par(3)*tanh(v/.18));
        z=P*[w;da;v+dv/2]; w=z(1); da=z(2); v=v+dv;
    end
end
end
