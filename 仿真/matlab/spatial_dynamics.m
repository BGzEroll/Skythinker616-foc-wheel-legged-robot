function [M,f,B,obs,pose]=spatial_dynamics(q,v,p)
% q 是世界位置、滚俯偏、两侧各自的轮轴前移量、下伸量和轮转角。
% v(4:6) 为世界角速度。M*dv = f+B*tau，闭链采用轮轴坐标解析消元。
cx=cos(q(4)); sx=sin(q(4)); cy=cos(q(5)); sy=sin(q(5)); cz=cos(q(6)); sz=sin(q(6));
R=[cz*cy cz*sy*sx-sz*cx cz*sy*cx+sz*sx;sz*cy sz*sy*sx+cz*cx sz*sy*cx-cz*sx;-sy cy*sx cy*cx];
axisY=R(:,2); omega=v(4:6); W=skew(omega);
M=zeros(12); f=zeros(12,1); B=zeros(12,6); obs=zeros(2,6);
A=zeros(11,1); H=zeros(11,12); bias=zeros(11,1);
origin=p.origin-p.ref;
D=R(:,[1 3]).*[1 -1];
for side=1:2
    i=6+3*(side-1); j=1+5*(side-1); m=3*(side-1);
    uv=i+(1:2); r=q(uv); u=v(uv);
    origin(:,j+(3:5))=repmat([r(1);0;-r(2)],1,3);
    for k=1:2
        signX=3-2*k; d=r-[signX*p.h;0]; len=norm(d);
        arg=(len^2+p.a^2-p.b^2)/(2*len*p.a);
        assert(abs(arg)<1,'五连杆达到几何极限，轮轴位置 %.4f %.4f',r(1),r(2))
        a=atan2(d(2),d(1))-signX*acos(arg);
        U=p.a*[cos(a);sin(a)]; L=d-U;
        F=[-U(2) -L(2);U(1) L(1)]; G=F\eye(2);
        % 速度雅可比及关节加速度中与广义加速度无关的项。
        rows=j+[k k+2];
        A(rows)=[a-p.a0(k);atan2(L(2),L(1))-p.b0(k)];
        H(rows,uv)=G;
        bias(rows)=G*[U L]*(G*u).^2;
    end
    A(j+5)=q(i+3); H(j+5,i+3)=1;
    B(:,m+(1:3))=[H(j+1,:);H(j+2,:);H(j+5,:)-H(j+3,:)]';
end
if nargout>4,pose=zeros(4,4,11);end
for j=1:11
    a=A(j); c=cos(a);s=sin(a);
    Q=R*[c 0 s;0 1 0;-s 0 c];
    arm=Q*p.arm(:,j); offset=R*origin(:,j); d=offset+arm;
    if nargout>4,pose(:,:,j)=[Q q(1:3)+offset-Q*p.origin(:,j);0 0 0 1];end
    Jw=[zeros(3) eye(3) zeros(3,6)]+axisY*H(j,:);
    Jv=[eye(3) -skew(d) zeros(3,6)]-skew(arm)*axisY*H(j,:);
    baseSpeed=zeros(3,1);
    if j>=4 && j<=6 || j>=9
        uv=7:8;if j>=9,uv=10:11;end
        Jv(:,uv)=Jv(:,uv)+D;
        baseSpeed=D*v(uv);
    end
    spin=axisY*(H(j,:)*v); w=omega+spin; S=skew(w);
    alpha=W*spin+axisY*bias(j);
    acc=W*W*offset+2*W*baseSpeed+S*S*arm-skew(arm)*alpha;
    I=Q*p.J(:,:,j)*Q';
    M=M+p.m(j)*(Jv'*Jv)+Jw'*I*Jw;
    f=f-Jv'*(p.m(j)*(acc+[0;0;p.g]))-Jw'*(I*alpha+S*I*w);
    if j==6 || j==11
        % 胎面以圆环近似。迭代求与纵向坡面相切的轮缘点。
        side=1+(j==11); hub=q(1:3)+offset+axisY*(3-2*side)*p.track/2;
        pt=hub;
        for it=1:4
            [height,slope]=spatial_road(pt(1),pt(2),p);
            n=[-slope;0;1]/hypot(1,slope);
            radial=n-axisY*(axisY'*n);
            pt=hub-(p.r-.006)*radial/norm(radial)-.006*n;
        end
        gap=(pt(3)-height)*n(3);
        Jc=Jv-skew(pt-q(1:3)-d)*Jw;
        vel=Jc*v; vn=n'*vel; vt=vel-n*vn;
        N=0;
        if gap<0
            N=max(0,-p.k*gap-p.damp*vn);
            force=N*n-min(p.slip,p.mu*N/max(norm(vt),eps))*vt;
            f=f+Jc'*force;
        end
        obs(side,:)=[hub' gap N norm(vt)];
    end
end
end

function S=skew(x)
S=[0 -x(3) x(2);x(3) 0 -x(1);-x(2) x(1) 0];
end
