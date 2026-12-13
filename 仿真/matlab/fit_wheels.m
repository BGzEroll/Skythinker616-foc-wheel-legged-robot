function [motor,trace,cruise]=fit_wheels
% 先拟合悬空角加速度，再用 CAD 转动惯量折算为仿真等效力矩。
p=spatial_params;
files=["L","R"];
folder=fullfile(fileparts(mfilename('fullpath')),'输入','轮速');
cruise=table;
for i=1:2
    d=readmatrix(fullfile(folder,files(i)+".csv"));
    assert(size(d,1)==3500 && all(abs(diff(d(:,1))-2000)<50))
    ref=d(:,2)/100; feedback=d(:,4)/100;
    train=1:1500; check=1501:3500;
    cost=@(x) mean((simulate(exp(x),ref(train),35)-feedback(train)).^2);
    par=exp(fminsearch(cost,log([5,4,12]),optimset('TolX',1e-5)));
    model=simulate(par,ref,35);
    motor.gain(i,1)=p.J(2,2,6)*par(1);
    motor.drag(i,1)=par(2);
    motor.friction(i,1)=par(3);
    motor.rmse(i,1)=sqrt(mean((model(check)-feedback(check)).^2));
    trace(i)=struct('t',d(:,1)*1e-6,'ref',ref,'speed',feedback,'model',model,'duty',d(:,6));
    fprintf('%s 角加速度增益 %.4f 速度项 %.4f 摩擦项 %.4f 阶跃/扫频 RMSE %.3f / %.3f rad/s\n',...
        files(i),par,sqrt(cost(log(par))),motor.rmse(i))
    if nargout<3, continue, end
    for limit=[35 55]
        prefix="cruise";
        if limit==55,prefix="tune";end
        % 独立巡航实验，不参与参数优化。平台开始 150 ms 后从角度增量估计均速。
        d=readmatrix(fullfile(folder,prefix+files(i)+".csv"));
        assert(size(d,1)==3500 && all(abs(diff(d(:,1))-2000)<50))
        angle=unwrap(d(:,3)*2*pi/4096);
        estimate=simulate(par,d(:,2)/100,limit);
        windows=[469 869;1000 1200;2219 2619;2750 2950];
        for k=1:4
            idx=windows(k,1)+76:windows(k,2);
            v=(angle(idx(end))-angle(idx(1)))*1e6/(d(idx(end),1)-d(idx(1),1));
            row=table(files(i),limit,d(idx(1),2)/100,v,mean(estimate(idx)),...
                mean(d(idx,5))/100,mean(d(idx,6)),...
                'VariableNames',{'wheel','maxI','ref_rad_s','angle_rad_s','model_rad_s','meanI','meanPWM'});
            cruise=[cruise;row];
        end
    end
end
end

function y=simulate(param,ref,limit)
% 先读上个周期的反馈，再执行两次 1 kHz PI。速度滤波近似 1 ms 平均转速。
h=.001; a=exp(-h/(.0009/2.8)); b=(1-a)*(.0009/2.8)/h;
v=0; w=0; I=0; c=0;
y=zeros(size(ref));
for i=1:numel(ref)
    y(i)=w;
    for j=1:2
        e=ref(i)-w;
        I=min(limit,max(-limit,I+.5*e));
        u=min(67,max(-67,32*e+I));
        avg=b*c+(1-b)*u;
        c=a*c+(1-a)*u;
        dv=h*param(1)*(avg-param(2)*v-param(3)*tanh(v/.18));
        w=w+(v+dv/2-w)/6;
        v=v+dv;
    end
end
end
