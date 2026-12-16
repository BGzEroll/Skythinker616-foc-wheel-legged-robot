function rover_lqi
% 纯滚动投影，500 Hz。速度伺服使用架空扫频延迟和带载等效一阶动态。
p=spatial_params;
out=fullfile('结果','联合控制');
if ~isfolder(out),mkdir(out);end
delay=zeros(1,2);
for side=1:2
    names=["servoL","servoR"];
    d=readmatrix(fullfile('输入','速度伺服',names(side)+".csv"));
    t=d(:,1)*1e-6; t=t-t(1501);
    take=t>0 & 1+4.75*t>=3 & 1+4.75*t<16;
    th=unwrap(d(:,3)*pi/2048);
    v=[0;0; (th(5:end)-th(1:end-4))./(t(5:end)-t(1:end-4));0;0];
    ph=2*pi*(t+2.375*t.^2);
    X=[sin(ph),cos(ph),ones(size(t))]; Y=[d(:,2)*.01 v d(:,4)*.01];
    z=X(take,:)\Y(take,:);h=complex(z(1,:),z(2,:));
    delay(side)=-angle(h(3)/h(2))/(2*pi*mean(1+4.75*t(take)));
end
fprintf('PLL ms %.3f %.3f\n',delay*1000)
% 起步、低位、25/50/75 mm。b 取基于旧实测稳定区间的有效值，保留 CAD 的摆动耦合。
points=[0 0 25 50 75];
file=fopen(fullfile(out,'rover_gains.h'),'w');
fprintf(file,'#pragma once\n// rover_lqi.m, 500 Hz, SI.\nnamespace rover {\n');
rows=[];
for j=1:numel(points)
    mm=points(j); L=.061+.001*mm;
    [M,~,rod]=body(p,L,0,0);
    e=1e-6;
    [~,f1]=body(p,L,e,0); [~,f2]=body(p,L,-e,0);
    [~,f3]=body(p,L,0,e); [~,f4]=body(p,L,0,-e);
    a=(f1-f2)/(2*e*M(2,2));g=(f4-f3)/(2*e*M(2,2));
    b0=M(2,1)/M(2,2);c=-M(2,3)/M(2,2);
    b=b0*(.865-.055*min(1,mm/50));
    tau=.016-.001*min(1,mm/25);
    % theta,omega,pitch,rate,yaw,yawRate,prevCommon,prevDiff,positionI,yawI
    F=zeros(10); F(1,2)=1;F(2,[2 7])=[-1 1]/tau;
    F(3,4)=1;F(4,:)=-b*F(2,:);F(4,3)=a;
    F(5,6)=1;F(6,[6 8])=[-1 2*p.r/p.track]/.030;
    F(9,[1 3])=1; F(10,5)=1;
    A=expm(.002*F);A(7:8,:)=0;B=zeros(10,2);B(7:8,:)=eye(2);
    wi=[2 12 2 1 1];rc=[.20 .16 .20 .20 .20];target=[.18 .45 .48 .48 .48];
    Q=diag([.08 .001 10 .05 30 .018 0 0 wi(j) .8]);
    R=diag([rc(j) .6]); D=diag([rc(j)*.10 .2]);
    E=zeros(2,10);E(1,2)=target(j);
    % 同时惩罚 u-E*x 与 u-u_prev。直接输出最优速度。
    [K,~,poles]=dlqr(A,B,Q+E'*R*E+B*D*B',R+D,-E'*R-B*D);
    K=-K;
    % 对实测 200 Hz 姿态保持和 500 Hz 不同步采样复核。
    worst=0;
    for latency=[6 8 10]
        for offset=0:1
            for tt=[.009,.016,.030]
                k=-K(1,[1 2 3 4 7 9]);
                worst=max(worst,settle_multirate(a,b0,tt,k,latency,offset,.5));
            end
        end
    end
    % 六输入为共差模轮速、共差模摆角目标、公共伸长和半轮距归一化的差动。
    % 关节由本地换相和 VMC 闭环执行。模型采用二阶等效刚度，隔离电流不可测状态。
    G=zeros(30);G(1:10,1:10)=F;
    % 11:18 为摆角、差摆、平均高度误差和归一化差高及其速度。
    for pair=1:4
        ix=9+pair*2; w=[42 42 48 48]; w=w(pair);
        G(ix,ix+1)=1;G(ix+1,[ix ix+1 26+pair])=[-w*w -1.6*w w*w];
    end
    % 关节参考的响应滞后和上一拍可实现的公共摆角、差高。
    G(23,[23 27])=[-12.5 12.5]; G(24,[24 30])=[-25 25];
    G(12,23)=G(12,27);G(12,27)=0;G(18,24)=G(18,30);G(18,30)=0;
    G(4,:)=G(4,:)+c*G(12,:);G(4,11)=G(4,11)-g;
    G(9,11)=rod;
    % 差摆改变两轮的相对地面速度。yaw 正方向为向左。
    G(6,:)=G(6,:)+2*(p.r*rod-L)/p.track*G(14,:);
    G(19,20)=1;G(20,[17 19 20])=[-900 -900 -48];
    G(21,3)=1;G(22,19)=1;
    H=expm(.002*G);A=H(1:24,1:24);A(7:8,:)=0;
    B=H(1:24,25:30);B(7:8,1:2)=eye(2);
    U=zeros(6,24);U(1:2,1:10)=K;
    U(1,11)=-g/a*K(1,3);U(1,12)=-.72*c*K(1,4);
    % 在双轮 LQI 与 VMC 工作点上求联合最优修正。支撑力迟滞由 VMC 内环吸收。
    % 原 coordinated.m 实机的慢调平作为代价中心，摆角和差高只各执行一次。
    U(3,[3 4 21])=[-.49 .009 -2.414];
    U(6,[19 20 22])=[.45 .012 2.4];
    Q2=diag([.001 .0001 .05 .00002 .15 .001 0 0 .001 .01 .04 .0001 .15 .001 120 .01 .15 .0001 .24 .00012 .08 .2 0 0]);
    [C,~,ev]=dlqr(A+B*U,B,Q2,diag([1 1 12 4 900 4]));
    J=U-C;
    fprintf('prior %.6f gain %.6f\n',max(abs(eig(A+B*U))), max(abs(ev)));

    if j==3
        % 在 25 mm 工作点注入角速度扰动，只验证局部模型中的反馈极性和恢复趋势。
        x=zeros(24,1);x(4)=.25;x(20)=-.12;
        recovery=zeros(1501,9);
        for i=1:size(recovery,1)
            u=J*x;
            recovery(i,:)=[.002*(i-1) x(3) x(19) u'];
            x=A*x+B*u;
        end
        cols={'time','pitch','roll','common','diff','swing','skew','lift','rollRequest'};
        writetable(array2table(recovery(1:5:end,:),'VariableNames',cols),fullfile(out,'impulse.csv'))
    end
    K(abs(K)<1e-7)=0; J(abs(J)<1e-7)=0;
    simple(:,:,j)=K; whole(:,:,j)=J;
    fprintf('mm %d CAD %.3f,%.4f worst %.6f\n',mm,a,b0,worst);disp(K(1,:))
    if j==3,disp(J);end
    rows(end+1,:)=[mm a b0 b c g rod tau max(abs(poles)) worst max(abs(ev))];
end
emit(file,'dual',simple);emit(file,'coupled',whole);
fprintf(file,'constexpr unsigned pllDelayUs=%d;\n}\n',round(mean(delay)*1e6));fclose(file);
writetable(array2table(rows,'VariableNames',{'mm','a','bCad','b','c','g','rod','tau','rhoDual','worstDelayed','rhoSix'}),fullfile(out,'poles.csv'))
end
function emit(f,name,G)
[n,m,l]=size(G);
fprintf(f,'inline constexpr float %s[%d][%d][%d]={\n',name,l,n,m);
for i=1:l
    fprintf(f,' {\n');
    for r=1:n
        fprintf(f,'  {');fprintf(f,'%.8ef,',G(r,:,i));fprintf(f,'},\n');
    end
    fprintf(f,' },\n');
end
fprintf(f,'};\n');
end
function [H,y,rod]=body(p,L,t,s)
q=zeros(12,1); q(5)=t; q([7 10])=L*sin(s); q([8 11])=L*cos(s);
q(3)=p.r+L*cos(t-s)+.001;
[M,f,B]=spatial_dynamics(q,zeros(12,1),p);
rod=-L*(B(7,3)*cos(s)-B(8,3)*sin(s));
T=zeros(12,3);
T([1 9 12],1)=[p.r;1;1];
T([1 3 5],2)=[p.r+L*cos(t-s);-L*sin(t-s);1];
T([1 3 7:12],3)=[p.r*rod-L*cos(t-s);L*sin(t-s);repmat([L*cos(s);-L*sin(s);rod],2,1)];
H=T'*M*T;y=T(:,2)'*f;
end
