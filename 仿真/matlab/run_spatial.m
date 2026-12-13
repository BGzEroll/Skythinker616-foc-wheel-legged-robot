function S=run_spatial(dt,duration)
% 自由浮动底盘，左右独立五连杆。积分步长与控制周期分开。
if nargin<1,dt=.0005;end
if nargin<2,duration=14;end
p=spatial_params; stride=round(p.sample/dt);
assert(abs(stride*dt-p.sample)<1e-10)
t=(0:dt:duration)'; N=numel(t); log=zeros(N,43);
speed=interp1([0 1 1.6 3.7 4.3 5.5 6.1 8.6 9.2 14],[0 0 .24 .24 0 0 -.209032258064516 -.209032258064516 0 0],t);
xRef=cumtrapz(t,speed);
target=interp1([0 .4 1.22 2.84 3.31 4.4 5.2 6 7.43 7.97 9.08 9.95 10.4 10.92 11.15 11.22 11.29 11.34 11.56 11.9 12.5 14],...
    [p.L p.L .085 .085 .108 .108 .116 .108 .108 .085 .085 p.L p.L .084 .084 .131 .104 .098 .091 .091 p.L p.L],t);
height=[.084 p.L .123];
for j=1:3,g(j)=spatial_gain(p,height(j));end
disp([g.rho])
q=g(2).q; v=zeros(12,1); q(5)=deg2rad(1);
q(3)=q(3)-p.L*(1-cos(q(5)));
air=false; landed=false;
for i=1:N
    [M,f,B,obs]=spatial_dynamics(q,v,p);
    if mod(i-1,stride)==0
        L=target(i);
        % 按实算轮位提前收腿，车体完全离开横梁后再抬高。
        distance=abs(mean(obs(:,1))-p.gate);
        if distance<.185
            w=max(0,(distance-.120)/.065);
            L=.083+(L-.083)*w*w*(3-2*w);
        end
        j=1+(L>height(2)); u=min(1,max(0,(L-height(j))/(height(j+1)-height(j))));
        K=(1-u)*g(j).K+u*g(j+1).K;
        ref=g(2).q; ref(1)=xRef(i); ref(3)=ref(3)+L-p.L;
        ref(8)=L-spatial_road(obs(1,1),obs(1,2),p);
        ref(11)=L-spatial_road(obs(2,1),obs(2,2),p);
        des=zeros(12,1); des(1)=speed(i); des([9 12])=speed(i)/p.r;
        err=[q-ref;v-des];
        cmd=(1-u)*g(j).tau+u*g(j+1).tau-K*err(g(2).ids);
        % 离地后卸去静态支撑力，用轮轴相对机身的位置和速度收腿。
        if t(i)>11.22 && ~landed
            if all(obs(:,5)==0),air=true;end
            if air && any(obs(:,5)>0),landed=true;end
            if air && ~landed
                for side=1:2
                    m=3*(side-1); rows=7+m:8+m; motors=1+m:2+m;
                    F=B(rows,motors)*cmd(motors);
                    F(2)=450*(.103-q(8+m))-11*v(8+m);
                    if v(3)<0
                        F(2)=F(2)-5.5*max(0,1-obs(side,4)/.012);
                    end
                    cmd(motors)=B(rows,motors)\F;
                end
            end
        end
        tau=min(p.limit,max(-p.limit,cmd));
    end
    log(i,:)=[q' v' tau' obs(1,:) obs(2,:) L];
    if mod(i-1,round(1/dt))==0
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
end
