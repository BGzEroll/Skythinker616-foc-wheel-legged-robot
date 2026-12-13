function T=wheel_search(limited)
% 由 12 V 实测建立模型。重放 DMA 估计测速噪声代价，分别搜索左右轮 PI。
if nargin==0,limited=false;end
root=fileparts(mfilename('fullpath'));
out=fullfile(root,'结果','精调');
if ~isfolder(out),mkdir(out);end
m=fit_fast("bus"); p=spatial_params;
names=["L","R"]; T=table;
if limited
    [kp,ki,cap]=ndgrid(34:2:46,600:100:1300,[.5 1 1.5 2 3]);
    bandwidth=420:30:510; file='limited.csv';
else
    [kp,ki,cap]=ndgrid(20:2:50,200:50:900,Inf);
    bandwidth=300:30:540; file='search.csv';
end
kp=kp(:);ki=ki(:);cap=cap(:);
for i=1:2
    for pll=bandwidth
        d=readmatrix(fullfile(root,'输入','轮速',"dmapllSteady"+names(i)+".csv"));
        a=unwrap(d(:,2)*m.quantum); t=cumsum(d(:,1))/64e6;
        observer=0; angle=a(1); v=zeros(size(t));
        for k=2:numel(t)
            dt=t(k)-t(k-1);
            angle=angle+observer*dt;
            e=a(k)-angle;
            observer=observer+dt*pll^2*e; angle=angle+2*dt*pll*e;
            v(k)=observer;
        end
        noise=std(v(t>.025),1);
        g=m.gain(i)/p.J(2,2,6);
        [step,sweep,over,late]=evaluate(m,g,m.drag(i),m.friction(i),pll,kp,ki,cap);
        [~,~,worst,~]=evaluate(m,1.15*g,m.drag(i),m.friction(i),pll,kp,ki,cap);
        [slow,~,~,~]=evaluate(m,.85*g,m.drag(i),m.friction(i),pll,kp,ki,cap);
        % 超调以 10 rad/s 步幅归一。追踪、慢响应、末段偏差及噪声均为代价。
        score=step+.5*slow+1.1*sweep+1.5*late+1.7*over+3*max(0,worst-.15)+.025*kp*noise;
        N=numel(kp); row=table(repmat(names(i),N,1),repmat(pll,N,1),kp,ki,cap,step,sweep,over,worst,late,kp*noise,score,...
            'VariableNames',{'wheel','pll','kp','ki','cap','step','sweep','over','worst','late','pwmNoise','score'});
        T=[T;row];
    end
end
writetable(T,fullfile(out,file))
for i=1:2
    W=T(T.wheel==names(i),:);
    if ~limited,disp(W(W.kp==32 & W.ki==500 & W.pll==360,:)),end
    [~,ix]=min(reshape(W.score,numel(kp),[]));
    disp(W(ix+(0:numel(ix)-1)*numel(kp),:))
end
end

function [step,sweep,over,late]=evaluate(m,g,b,f,pll,kp,ki,cap)
h=m.h; a=exp(-h/m.electrical); b0=(1-a)*m.electrical/h;
P=pll_transition(pll,h);
v=zeros(size(kp)); w=v; da=v; I=v; c=v; step=v; late=v; over=v; sweep=v;
% 阶梯、回零、低速换向和扫频。每个指令保持两个 PI 周期。
t=(0:599)'*.002;
r=[repelem([2 6 14 24 14 0 -2 2 .5 -.5 0]',75);1.8*sin(2*pi*(t+19/2.4*t.^2))];
for k=1:numel(r)
    for j=1:2
        e=r(k)-w;
        next=I+min(cap,max(-cap,h*ki.*e));
        u=kp.*e+next; I=next;
        avg=b0*c+(1-b0)*u; c=a*c+(1-a)*u;
        dv=h*g*(avg-b*v-f*tanh(v/.18));
        z=v+dv/2;
        w0=w;
        w=P(1,1)*w+P(1,2)*da+P(1,3)*z;
        da=P(2,1)*w0+P(2,2)*da+P(2,3)*z;
        v=v+dv;
    end
    if k<=825
        step=step+abs(v-r(k));
        if mod(k-1,75)>=50,late=late+abs(v-r(k));end
        if k>225 && k<=300,over=max(over,(v-24)/10);end
    else
        sweep=sweep+(w-r(k)).^2;
    end
end
step=step/825; late=late/275; sweep=sqrt(sweep/600);
end
