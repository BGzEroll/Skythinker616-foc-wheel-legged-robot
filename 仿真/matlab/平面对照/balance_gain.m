function K=balance_gain(p,L)
% sys_calc.m 在直立位置的线性方程，状态顺序 theta, dtheta, x, dx, phi, dphi。
M=p.m(1); r=p.r; g=9.80665; l=L*p.ratio; mp=p.mp;
H=M*L+mp*l;
P=[M+mp+p.mw+p.J(6,3)/r^2 H; H p.Ip+M*L^2+mp*l^2];
A=zeros(6);B=zeros(6,2);A(1:2:5,2:2:6)=eye(3);
A([4 2],1)=P\[0;g*H];B([4 2],:)=P\[1/r 0;-1 1];
B(6,2)=1/p.J(1,3);
S=c2d(ss(A,B,eye(6),zeros(6,2)),.005);
% 速度跟踪时作者将位移误差接为零，保留原 Q、R 便于比较。
K=dlqr(S.A,S.B,diag([1 10 100 20 1000 1]),eye(2));
end
