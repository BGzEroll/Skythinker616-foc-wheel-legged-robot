function [m,trace]=fit_fast
% v1.2.0 重新用阶跃辨识，以扫频段和单独巡航数据验证。
p=spatial_params;
m=wheel_config(struct); m.pll=360;
folder=fullfile(fileparts(mfilename('fullpath')),'输入','轮速');
names=["L" "R"];
P=pll_transition(m.pll,m.h);
for i=1:2
    d=readmatrix(fullfile(folder,"fast"+names(i)+".csv"));
    assert(size(d,1)==3500 && all(abs(diff(d(:,1))-2000)<50) && all(d(2:end,7)==129))
    ref=d(:,2)/100; feedback=d(:,4)/100;
    train=1:1500; check=1501:3500;
    objective=@(x) mean((simulate(m,P,exp(x),ref(train))-feedback(train)).^2);
    par=exp(fminsearch(objective,log([3 2.5 16/i]),optimset('TolX',1e-5)));
    model=simulate(m,P,par,ref);
    m.gain(i,1)=p.J(2,2,6)*par(1);
    m.drag(i,1)=par(2); m.friction(i,1)=par(3);
    m.rmse(i,1)=sqrt(mean((model(check)-feedback(check)).^2));
    trace(i)=struct('t',d(:,1)*1e-6,'ref',ref,'speed',feedback,'model',model,'duty',d(:,6));
    fprintf('%s 增益 %.5f 速度项 %.5f 摩擦项 %.5f 阶跃/扫频 RMSE %.4f / %.4f rad/s\n',...
        names(i),par,sqrt(objective(log(par))),m.rmse(i))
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
