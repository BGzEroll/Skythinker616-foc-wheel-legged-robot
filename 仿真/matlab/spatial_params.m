function p=spatial_params
% FreeCAD 坐标，前、左、上。全程使用 m、kg、s、rad。
inputs=fullfile(fileparts(mfilename('fullpath')),'输入');
T=readtable(fullfile(inputs,'inertia.csv'),'VariableNamingRule','preserve','TextType','string','Encoding','UTF-8');
D=readtable(fullfile(inputs,'parameters.csv'),'VariableNamingRule','preserve','TextType','string','Encoding','UTF-8');
mm=@(key) D{startsWith(D{:,1},key),4}/1000;
p.a=mm("大腿两轴"); p.b=mm("小腿两轴"); p.h=mm("同侧两关节")/2;
p.r=mm("装胎外径")/2; p.track=mm("左右轮距");
p.L=p.a*sind(33)+sqrt(p.b^2-(p.h+p.a*cosd(33))^2);
p.names=["BodyFrame","Upper","Upper001","Lower","Lower001","Wheel",...
    "Upper002","Upper003","Lower002","Lower003","Wheel001"];
[~,idx]=ismember(p.names,T{:,3}); assert(all(T{idx,1}==2))
p.m=T{idx,4}/1000; p.c=T{idx,14:16}'/1000; p.g=9.80665;
p.ref=[0;0;p.L+p.r];
p.origin=p.ref+[0 p.h -p.h 0 0 0 p.h -p.h 0 0 0;zeros(1,11);...
    0 0 0 -p.L -p.L -p.L 0 0 -p.L -p.L -p.L];
p.arm=p.c-p.origin;
p.mass=sum(p.m); p.center=p.c*p.m/p.mass;
I=zeros(3);
for j=1:11
    u=T{idx(j),17:22}; d=p.c(:,j)-p.center;
    p.J(:,:,j)=[u(1) u(2) u(3);u(2) u(4) u(5);u(3) u(5) u(6)];
    I=I+p.J(:,:,j)+p.m(j)*((d'*d)*eye(3)-d*d');
end
assert(abs(p.mass-T{1,4}/1000)<1e-10 && norm(p.center-T{1,14:16}'/1000)<1e-10)
assert(norm(I([1 4 7 5 8 9])-T{1,17:22})<1e-10)
p.inertia=I;
p.a0=deg2rad([33;147]); b=acos((p.h+p.a*cosd(33))/p.b);
p.b0=[pi-b;b];
p.k=18000; p.damp=32; p.mu=.85; p.slip=65;
p.limit=repmat([.22;.22;.04],2,1); p.sample=.002;
p.gate=.185; p.width=.032; p.clearance=.160;
p.bump=.010; p.road=[.38 .46 .50 .58];
end
