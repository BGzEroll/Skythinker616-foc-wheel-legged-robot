function [Ad,Bd,Q,R]=vmc_augmented(A,D,B,w,m,T,C)
% 21 维机械状态外，含 PLL 速度、积分、等效电气状态、上一拍执行指令、PLL 角差。
% 输入为两侧 [摆动力矩, 支撑力, 轮速]。C 是静态支撑时 VMC 对姿态的导数。
wh=[3 6]; H=[zeros(2,9) B(:,wh)']; G=diag(m.gain);
A=A-D(:,wh)*G*diag(m.drag)*H;
E=zeros(27); E(1:21,1:23)=[A D(:,wh)*G];
rate=diag(ones(2,1)./m.electrical); pll=diag(ones(2,1).*m.pll);
E(22:23,22:23)=-rate;
E(24:25,26:27)=pll^2;
E(26:27,:)=[H zeros(2) -eye(2) -2*pll];
F=[D;zeros(6)]; F(:,wh)=[zeros(21,2);rate;zeros(4,2)];
P=expm([E F;zeros(6,33)]*m.h);
X=eye(41); x=X(1:21,:); vf=X(22:23,:); I=X(24:25,:);
c=X(26:27,:); old=X(28:33,:); da=X(34:35,:);
cmd=T*X(36:41,:)+C*x;
n=round(m.sample/m.h); delay=round(m.delay/m.h);
assert(abs(n*m.h-m.sample)<1e-10 && delay<=n && abs(delay*m.h-m.delay)<1e-10)
for j=1:n
    u=cmd;
    if j<=delay,u=old;end
    e=u(wh,:)-vf;
    I=I+m.h*m.ki.*e;
    u(wh,:)=m.kp.*e+I;
    y=P(1:27,:)*[x;c;vf;da;u];
    x=y(1:21,:); c=y(22:23,:); vf=y(24:25,:); da=y(26:27,:);
end
Z=[x;vf;I;c;cmd;da];
Ad=Z(:,1:35); Bd=Z(:,36:41);
Q=diag([w .003 .003 .0005 .0005 .0001 .0001 zeros(1,8)].^2);
R=T'*diag([1 1 .00025 1 1 .00025])*T;
end
