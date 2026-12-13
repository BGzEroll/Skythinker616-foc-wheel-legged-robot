function check_spatial(S)
% 用 CAD 参考姿态和实际回放矩阵交叉检查，长度单位 m。
p=S.p; q=zeros(12,1);q(3)=p.L+p.r;q([8 11])=p.L;
[M,~,~,~,A]=spatial_dynamics(q,zeros(12,1),p);
assert(max(abs(A-eye(4)),[],'all')<1e-12)
assert(norm(M(1:3,1:3)-p.mass*eye(3))<1e-10)
d=p.center-p.ref;
assert(norm(M(4:6,4:6)-p.inertia-p.mass*((d'*d)*eye(3)-d*d'))<1e-10)
% 任意倾斜姿态下，无触地、无驱动力矩且初速度为零，所有部件应一起自由下落。
q(3)=.5;q(4:6)=[.2;-.1;.05];q(8)=.09;q(11)=.112;
[M,f]=spatial_dynamics(q,zeros(12,1),p);
assert(norm(M\f+[0;0;p.g;zeros(9,1)])<1e-8)
err=0;
for side=1:2
    j=1+5*(side-1);y=(3-2*side)*p.track/2;
    ax=[0;y;p.r;1];
    for k=1:2
        s=3-2*k;
        knee=[s*(p.h+p.a*cosd(33));y;p.ref(3)-p.a*sind(33);1];
        pairs=[1 j+k; j+k j+k+2; j+k+2 j+5];
        pts=[s*p.h y p.ref(3) 1;knee';ax'];
        for n=1:3
            delta=S.pose(:,:,pairs(n,1),:)-S.pose(:,:,pairs(n,2),:);
            err=max(err,max(abs(pagemtimes(delta,pts(n,:)')),[],'all'));
        end
    end
end
fprintf('三维回放 %d 帧，髋、膝和轮端的最大单轴闭合误差 %.3g m\n',numel(S.frames),err)
assert(err<1e-10)
end
