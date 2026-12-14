function g=spatial_gain(p,L)
% 在双轮静止接地的工作点对 11 刚体模型线性化，输入为六个电机力矩。
q=zeros(12,1); q([8 11])=L; q(3)=L+p.r-p.mass*p.g/(2*p.k);
v=zeros(12,1); ids=[1 3:8 10 11 13:24];
[~,f,B]=spatial_dynamics(q,v,p);
tau=-B\f;
x=[q;v]; n=numel(ids); A=zeros(n); e=1e-7;
for i=1:n
    a=x; b=x; a(ids(i))=e+x(ids(i)); b(ids(i))=x(ids(i))-e;
    A(:,i)=(rate(a,tau,p,ids)-rate(b,tau,p,ids))/(2*e);
end
[M,~,B]=spatial_dynamics(q,v,p);
D=[zeros(9,6);M\B];

% 平移、姿态、两侧轮轴位置和全部速度的权重。横向位置无直接驱动。
w=[6 27 5 6 3 32 24 32 24 1.7 .1 .9 .13 .12 .12 .6 .55 .003 .6 .55 .003];
if isfield(p,'wheel') && isfield(p.wheel,'pll')
    if isfield(p.wheel,'bench')
        w([1 4 7 9 10])=p.wheel.bench.weights;
    end
    T=vmc_map(q,B); tau([3 6])=0; tau=T\tau;
    C=zeros(6,n);
    for i=find(ismember(ids,[7 8 10 11]))
        a=q; b=q; a(ids(i))=a(ids(i))+e; b(ids(i))=b(ids(i))-e;
        [~,~,Ba]=spatial_dynamics(a,v,p); [~,~,Bb]=spatial_dynamics(b,v,p);
        C(:,i)=(vmc_map(a,Ba)-vmc_map(b,Bb))*tau/(2*e);
    end
    [Ad,Bd,Q,R]=vmc_augmented(A,D,B,w,p.wheel,T,C);
    [K,~,poles]=dlqr(Ad,Bd,Q,R);
elseif isfield(p,'wheel')
    [Ad,Bd,Q,R]=wheel_augmented(A,D,B,w,p.wheel);
    tau([3 6])=0;
    [K,~,poles]=dlqr(Ad,Bd,Q,R);
else
    S=c2d(ss(A,D,eye(n),zeros(n,6)),p.sample);
    [K,~,poles]=dlqr(S.A,S.B,diag(w.^2),diag([1 1 12 1 1 12]));
end
g=struct('K',K,'q',q,'tau',tau,'ids',ids,'rho',max(abs(poles)));
if isfield(p,'wheel') && isfield(p.wheel,'pll'),g.hold=T*tau;end
end
function y=rate(x,t,p,ids)
[M,f,B]=spatial_dynamics(x(1:12),x(13:24),p);
z=[x(13:24);M\(f+B*t)];
y=z(ids);
end
