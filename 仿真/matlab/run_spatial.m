function S=run_spatial(dt,duration,m)
% 自由浮动底盘，左右独立五连杆。积分步长与控制周期分开。
if nargin<1,dt=.0005;end
if nargin<2,duration=14;end
p=spatial_params; useSpeed=nargin==3;
pitch=1; vmc=useSpeed && isfield(m,'pll');
if useSpeed
    if isfield(m,'bump'),p.bump=m.bump;end
    p.wheel=m; p.sample=m.sample; pitch=m.pitch;
    inner=round(m.h/dt); lag=round(m.delay/dt);
    assert(inner>=1 && abs(inner*dt-m.h)<1e-10)
end
stride=round(p.sample/dt);
assert(abs(stride*dt-p.sample)<1e-10)
t=(0:dt:duration)'; N=numel(t); log=zeros(N,43);
time=t;
if useSpeed
    % 同程降速仅拉长行驶段，保留后续起跳和落地时序。
    time=min(t*m.pace,9.2)+max(t-9.2/m.pace,0);
end
speed=interp1([0 1 1.6 3.7 4.3 5.5 6.1 8.6 9.2 14],[0 0 .24 .24 0 0 -.209032258064516 -.209032258064516 0 0],time);
if useSpeed, speed=m.pace*m.scale*speed;end
xRef=cumtrapz(t,speed);
target=interp1([0 .4 1.22 2.84 3.31 4.4 5.2 6 7.43 7.97 9.08 9.95 10.4 10.92 11.15 11.22 11.29 11.34 11.56 11.9 12.5 14],...
    [p.L p.L .085 .085 .108 .108 .116 .108 .108 .085 .085 p.L p.L .084 .084 .131 .104 .098 .091 .091 p.L p.L],time);
height=[.084 p.L .123];
bench=vmc && isfield(m,'bench');
if bench
    [xRef,speed,target]=m.bench.profile(t);
    height=m.bench.height;
    p.limit([1 2 4 5])=m.bench.limit;
    p.bump=0;
end
for j=1:3,g(j)=spatial_gain(p,height(j));end
disp([g.rho])
q=g(2).q; v=zeros(12,1); q(5)=deg2rad(pitch);
q(3)=q(3)-height(2)*(1-cos(q(5)));
air=false; landed=false;
if useSpeed
    wh=[3 6]; prev=g(2).tau; prev(wh)=0; cmd=prev;
    vf=zeros(2,1); I=vf; c=vf; angle=vf; enc=vf; duty=vf;
    if vmc
        [~,~,B]=spatial_dynamics(q,v,p);
        cmd=vmc_map(q,B)*cmd;
        da=vf; P=blkdiag(pll_transition(m.pll(1),dt),pll_transition(m.pll(end),dt));
        virtualLog=zeros(N,6);
        if bench
            hip=[1 2 4 5]; actual=cmd(hip);
        end
    end
    motorLog=zeros(N,12); a=exp(-dt./m.electrical); b=(1-a).*m.electrical/dt;
end
for i=1:N
    [M,f,B,obs]=spatial_dynamics(q,v,p);
    if useSpeed
        omega=B(:,wh)'*v;
        if vmc
            measured=round(angle/m.quantum)*m.quantum;
            z=reshape(P*reshape([vf da (measured-enc)/dt]',6,1),3,2);
            vf=z(1,:)'; da=z(2,:)'; enc=measured;
        elseif mod(i-1,inner)==0
            measured=round(angle/m.quantum)*m.quantum;
            vf=vf+m.alpha*((measured-enc)/m.h-vf);
            enc=measured;
        end
    end
    if mod(i-1,stride)==0
        L=target(i);
        % 按实算轮位提前收腿，车体完全离开横梁后再抬高。
        distance=abs(mean(obs(:,1))-p.gate);
        if ~bench && distance<.185
            w=max(0,(distance-.120)/.065);
            L=.083+(L-.083)*w*w*(3-2*w);
        end
        j=1+(L>height(2)); u=min(1,max(0,(L-height(j))/(height(j+1)-height(j))));
        K=(1-u)*g(j).K+u*g(j+1).K;
        ref=g(2).q; ref(1)=xRef(i); ref(3)=ref(3)+L-height(2);
        ref(8)=L-spatial_road(obs(1,1),obs(1,2),p);
        ref(11)=L-spatial_road(obs(2,1),obs(2,2),p);
        des=zeros(12,1); des(1)=speed(i); des([9 12])=speed(i)/p.r;
        err=[q-ref;v-des];
        state=err(g(2).ids);
        base=(1-u)*g(j).tau+u*g(j+1).tau;
        if useSpeed
            prev=cmd;
            s=speed(i)/p.r; base(wh)=s;
            bias=m.drag*s+m.friction*tanh(s/.18);
            if vmc
                T=vmc_map(q,B);
                hold=(1-u)*g(j).hold+u*g(j+1).hold; hold(wh)=s;
                state=[state;vf-s;I-bias;c-bias;prev-hold;da];
            else
                state=[state;vf-s;I-bias;c-bias;prev-base];
            end
        end
        cmd=base-K*state;
        if vmc
            virtual=cmd;
            cmd=T*virtual;
        end
        % 离地后卸去静态支撑力，用轮轴相对机身的位置和速度收腿。
        if ~bench && time(i)>11.22 && ~landed
            if all(obs(:,5)==0),air=true;end
            if air && any(obs(:,5)>0),landed=true;end
            if air && ~landed
                for side=1:2
                    off=3*(side-1); rows=7+off:8+off; motors=1+off:2+off;
                    F=B(rows,motors)*cmd(motors);
                    F(2)=450*(.103-q(8+off))-11*v(8+off);
                    if v(3)<0
                        F(2)=F(2)-5.5*max(0,1-obs(side,4)/.012);
                    end
                    cmd(motors)=B(rows,motors)\F;
                end
            end
        end
        if useSpeed
            cmd(wh)=round(100*min(m.maxRef,max(-m.maxRef,cmd(wh))))/100;
        else
            tau=min(p.limit,max(-p.limit,cmd));
        end
    end
    if useSpeed
        active=cmd;
        if mod(i-1,stride)<lag,active=prev;end
        if mod(i-1,inner)==0
            e=active(wh)-vf;
            if vmc
                [I,duty]=wheel_pi(m,I,e);
            else
                I=min(m.maxI,max(-m.maxI,I+m.h*m.ki*e));
                duty=fix(min(m.maxU,max(-m.maxU,m.kp*e+I)));
            end
        end
        tau=min(p.limit,max(-p.limit,active));
        if bench
            % 关节执行器的力矩误差、滞后、库仑摩擦为敏感性分析输入。
            bch=m.bench;
            desired=tau(hip).*(1+bch.gain*[1;1;-1;-1]);
            actual=desired+(actual-desired)*exp(-dt/max(bch.lag,eps));
            tau(hip)=actual-bch.friction*tanh((B(:,hip)'*v)/.02);
        end
        avg=b.*c+(1-b).*duty;
        tau(wh)=(1+m.skew*[1;-1]).*m.gain.*(avg-m.drag.*omega-m.friction.*tanh(omega/.18));
        c=a.*c+(1-a).*duty;
        angle=angle+dt*(omega+dt*(B(:,wh)'*(M\(f+B*tau)))/2);
        if vmc,virtualLog(i,:)=virtual';end
        motorLog(i,:)=[cmd(wh);omega;vf;I;duty;c]';
        if abs(q(5))>pi/6
            error('wheel:fall','%.4f s 俯仰超过 30 度',t(i))
        end
    end
    log(i,:)=[q' v' tau' obs(1,:) obs(2,:) L];
    if ~useSpeed && mod(i-1,round(1/dt))==0
        fprintf('%.1f s  x %.3f  y %.4f  z %.3f  滚俯偏 %+.2f %+.2f %+.2f°  左右支撑力 %.2f %.2f N\n',t(i),q(1:3),rad2deg(q(4:6)),obs(:,5))
        drawnow limitrate
    end
    v=v+dt*(M\(f+B*tau));
    % ZYX 欧拉角的导数由世界角速度换算，角动量方程在世界系内求解。
    z=q(6); y=q(5);
    rollRate=(cos(z)*v(4)+sin(z)*v(5))/cos(y);
    dq=v; dq(4:6)=[rollRate;-sin(z)*v(4)+cos(z)*v(5);v(6)+sin(y)*rollRate];
    q=q+dt*dq;
end
S=struct('p',p,'t',t,'q',log(:,1:12),'v',log(:,13:24),'tau',log(:,25:30),...
    'left',log(:,31:36),'right',log(:,37:42),'target',log(:,43),'xRef',xRef,'speed',speed);
if useSpeed,S.wheel=motorLog;end
if vmc,S.virtual=virtualLog;end
end
