function gap=gate_clearance(T)
% 逐帧把六组 CAD 网格投影到纵向平面，求各自凸包在横梁宽度内的最高点。
% 立柱内间距 248 mm，车宽 204.3 mm，平面模型无横移。
c=course_spec;
left=c.gate-c.width/2; right=c.gate+c.width/2;
[mesh,X,Z,A]=robot_mesh(T);
gap=nan(height(T),1);
for j=1:6
    q=mesh(j).V(:,[1 3]); q=q(convhull(q),:);
    idx=find(abs(X(:,j)-c.gate)<=c.width/2+max(vecnorm(q,2,2)));
    for i=idx'
        a=A(i,j); u=cos(a); v=sin(a);
        x=X(i,j)+q(:,1)*u-q(:,2)*v;
        z=Z(i,j)+q(:,1)*v+q(:,2)*u;
        top=z(x>=left & x<=right);
        for edge=[left right]
            k=find((x(1:end-1)-edge).*(x(2:end)-edge)<0);
            top=[top;z(k)+(edge-x(k)).*(z(k+1)-z(k))./(x(k+1)-x(k))];
        end
        gap(i)=min([gap(i);c.clearance-top],[],'omitnan');
    end
end
end
