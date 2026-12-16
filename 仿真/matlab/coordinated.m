function coordinated
% 从 11 刚体的质量矩阵消去双轮纯滚动约束，公共摆角正向为轮轴向前。
p=spatial_params;
out=fullfile('结果','回稳');
W=readmatrix(fullfile(out,'vmc_height.csv'));
K0=-W(7,2:7);
rows=[];
for mm=[15 25 37 50 62]
    L=.061+.001*mm;
    [M,~,B]=body(p,L,0,0);
    e=1e-6;
    [~,f1]=body(p,L,e,0); [~,f2]=body(p,L,-e,0);
    [~,f3]=body(p,L,0,e); [~,f4]=body(p,L,0,-e);
    a=(f1-f2)/(2*e*M(2,2));
    g=(f4-f3)/(2*e*M(2,2));
    b=M(2,1)/M(2,2); c=-M(2,3)/M(2,2);
    fprintf('%3d a %.1f b %.3f c %.3f g %.2f ratio %.3f rod %.3f\n',mm,a,b,c,g,g/a,B);
    [A,B]=plant(a,b,c,g,.015,42);
    U=[K0 -K0(3)*.98 -K0(4)*c 0;zeros(1,9)];
    Q=diag([.01 .001 1 .0001 0 .01 .04 .0001 6]);
    K=U-dlqr(A+B*U,B,Q,diag([3 1]));
    for tau=[.012 .015 .020]
        for w=[30 50]
            [A,B]=plant(a,b,c,g,tau,w);
            for on=0:1
                r=trial(A,B,a,on,mm,.026,p.track/2);
                rows(end+1,:)=[mm tau w on r]; %#ok<AGROW>
            end
        end
    end
    if mm==37
        [A,B]=plant(a,b,c,g,.015,42);
        disp('37 mm 大扰动')
        disp(trial(A,B,a,1,mm,.125,p.track/2))
    end
    disp(K)
end
names={'mm','tau','leg_rate','on','held_pitch','held_roll','release_pitch','release_roll','peak_speed','peak_cmd','peak_mm'};
writetable(array2table(rows,'VariableNames',names),fullfile(out,'level.csv'))
for on=0:1
    disp(max(rows(rows(:,4)==on,5:end)))
end
end

function r=trial(A,B,a,on,mm,force,halfTrack)
% 用实车低/高两组增益插值。附加项按联合解约简，计入腿摆反馈滤波及姿态采样。
dt=.002; x=zeros(9,1); b=min(1,max(0,(mm-6)/22));b=b*b*(3-2*b);
K=(1-b)*[5.548154 2.782816 73.606805 9.485124 -.044789 8.745432]+...
   b*[2.294613 2.127344 89.478784 11.999146 -.037429 2.19451];
p0=deg2rad(3.5);x(3)=p0;x(1)=-p0;x(6)=-(K(3)-K(1))*p0/K(6);
limit=.11+.13*max(0,min([1 (mm-15)/15 (60-mm)/16]));
trim=0;roll=deg2rad(2);droll=0;ri=0;diff=0;ang=0;speed=0;z=zeros(5000,5);
for i=1:5000
    if mod(i,5)==1 || mod(i,5)==3
        p=x(3);q=x(4);rho=roll;dr=droll;
    end
    load=double(i>1750 && i<=3000);
    da=.1*(x(7)-ang);ang=ang+da;speed=speed+.05*(da/dt-speed);
    if on
        trim=trim+sat((sat(-.49*p+.009*q-2.414*x(9),limit)-trim)*.025,.00044);
        ri=sat(ri+.002*2.4*rho,.062);
        diff=diff+sat((sat(halfTrack*(.45*rho+.012*dr+ri),.0055)-diff)*.05,.00004);
    end
    u=K*[x(1:2);p-.98*on*ang;q-.65*on*speed;x(5:6)];
    u=sat(x(5)+(u-x(5))/(1+4*(1-b)+on*min(1,max(0,(39-mm)/14))),40);
    v=A*x+B*[u;trim+.012*load];
    % 恒定负载偏矩 + 保持 2.5 s 的附加偏矩。横滚采用单独的一阶差动模型。
    v(4)=v(4)-dt*a*(p0+load*force);
    v(6)=x(6)+dt*(x(1)+p-.98*on*ang);
    v(9)=sat(x(9)+dt*p,limit/2.414);
    droll=(deg2rad(2+load)-diff/halfTrack-roll)/.05;roll=roll+dt*droll;
    x=v;z(i,:)=[rad2deg([p roll]) x(2) u .0325*(x(1)+p-.98*ang)*1000];
end
r=[max(abs(z(2751:3000,1:2))) max(abs(z(4501:end,1:2))) max(abs(z(:,3:end)))];
end
function y=sat(x,l)
y=min(l,max(-l,x));
end
function [A,B]=plant(a,b,c,g,tau,w)
% 轮角、轮速、俯仰、俯仰角速度、上一拍轮速指令、位置积分、摆角、摆速、俯仰积分
F=zeros(10);
F(1,2)=1;F(2,[2 5])=[-1 1]/tau;F(3,4)=1;
F(6,[1 3 7])=[1 1 -.9];F(7,8)=1;
F(8,[7 8 10])=[-w^2 -1.6*w w^2];F(9,3)=1;
F(4,:)=-b*F(2,:)+c*F(8,:);F(4,[3 7])=F(4,[3 7])+[a -g];
M=expm(.002*F);A=M(1:9,1:9);A(5,:)=0;B=[zeros(9,1) M(1:9,10)];B(5,1)=1;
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
