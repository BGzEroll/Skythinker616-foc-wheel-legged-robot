function worst=vmc_vectors
% 独立的 11 刚体动力学雅可比与微小虚位移验证，覆盖两侧和偏心腿形。
p=spatial_params; R=[]; worst=0;
for L=[.072 .075 .078 .084 p.L .123 .145]
    for u=[-.006 0 .006]
        q=zeros(12,1);q(3)=p.r+L+.001;q([7 10])=[u -u];q([8 11])=L;
        [~,~,B]=spatial_dynamics(q,zeros(12,1),p);
        T=vmc_map(q,B);
        for k=[0 3]
            r=q([7 8]+k); leg=k+[1 2];
            for v=[0 1;1 0;.012 4.5;-.03 3.7]'
                tau=T(leg,leg)*v;
                e=[1;-.6]*1e-7;
                [a,x]=coords(r+e,p); [b,y]=coords(r-e,p);
                err=abs(tau'*(a-b)-v'*(x-y))/(2*norm(e));
                worst=max(worst,err);
                R=[R; r' v' tau']; %#ok<AGROW>
            end
        end
    end
end
assert(worst<1e-6)
writematrix(R,'vmc_vectors.csv')
end

function [a,x]=coords(r,p)
dx=r(1)-[p.h;-p.h]; D=hypot(dx,r(2));
a=atan2(r(2),dx)-[1;-1].*acos((p.a^2+D.^2-p.b^2)./(2*p.a*D));
x=[atan2(r(1),r(2));norm(r)];
end
