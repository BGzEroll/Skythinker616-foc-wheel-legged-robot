function [Ad,Bd,Q,R]=wheel_augmented(A,D,B,w,m)
% 以 1 个内环周期为基准离散化。状态按 21 机械、2 测速、2 积分、
% 2 等效电流、6 上周期指令排列。输入为四个髋力矩及两路速度。
wh=[3 6]; H=[zeros(2,9) B(:,wh)']; G=diag(m.gain);
% 以转动区的斜率设计，库仑摩擦留给非线性验证。
A=A-D(:,wh)*G*diag(m.drag)*H;
E=[A D(:,wh)*G; zeros(2,21) -eye(2)/m.electrical];
F=[D;zeros(2,6)]; F(:,wh)=[zeros(21,2);eye(2)/m.electrical];
P=expm([E F;zeros(6,29)]*m.h);
% 每次用当时的积分、滤波速度算占空比，再推进机械与电气状态。
X=eye(39); x=X(1:21,:); vf=X(22:23,:); I=X(24:25,:);
c=X(26:27,:); old=X(28:33,:); cmd=X(34:39,:);
n=round(m.sample/m.h); delay=round(m.delay/m.h);
assert(abs(n*m.h-m.sample)<1e-10 && delay<=n && abs(delay*m.h-m.delay)<1e-10)
for j=1:n
    u=cmd;
    if j<=delay,u=old;end
    e=u(wh,:)-vf;
    I=I+m.h*m.ki*e;
    u(wh,:)=m.kp*e+I;
    y=P(1:23,:)*[x;c;u];
    vf=(1-m.alpha)*vf+m.alpha*H*(x+y(1:21,:))/2;
    x=y(1:21,:); c=y(22:23,:);
end
Z=[x;vf;I;c;cmd];
Ad=Z(:,1:33); Bd=Z(:,34:39);
Q=diag([w .003 .003 .0005 .0005 .0001 .0001 zeros(1,6)].^2);
R=diag([1 1 .00025 1 1 .00025]);
end
