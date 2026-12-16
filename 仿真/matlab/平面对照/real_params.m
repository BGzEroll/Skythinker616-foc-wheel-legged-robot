function p=real_params
% FreeCAD 以 x 向前、z 向上，Simscape 以 x 向前、y 向上。
inputs=fullfile(fileparts(fileparts(mfilename('fullpath'))),'输入');
T=readtable(fullfile(inputs,'inertia.csv'),'VariableNamingRule','preserve','TextType','string','Encoding','UTF-8');
D=readtable(fullfile(inputs,'parameters.csv'),'VariableNamingRule','preserve','TextType','string','Encoding','UTF-8');
mm=@(key) D{startsWith(D{:,1},key),4}/1000;
p.a=mm("大腿两轴"); p.b=mm("小腿两轴"); p.h=mm("同侧两关节")/2;
p.r=mm("装胎外径")/2; p.track=mm("左右轮距"); p.tyreWidth=mm("单胎宽度");
p.flex=33; k=p.h+p.a*cosd(p.flex); z=sqrt(p.b^2-k^2);
p.L=z+p.a*sind(p.flex); p.shin=atan2d(z,k);
% 只统计装配下一级的 11 个刚体。参考姿态全局张量已经是 kg·m²。
top=T(T{:,1}==1,:); T=T(T{:,1}==2,:);
p.mass=top{1,4}/1000;
id=T{:,3}; m=T{:,4}/1000;
s={id=="BodyFrame",ismember(id,["Upper","Upper002"]),ismember(id,["Upper001","Upper003"]),...
    ismember(id,["Lower","Lower002"]),ismember(id,["Lower001","Lower003"]),ismember(id,["Wheel","Wheel001"])};
assert(isequal(sum([s{:}]),[1 2 2 2 2 2]) && all(sum([s{:}],2)==1))
C=[1 0 0;0 0 1;0 -1 0];
xyz=T{:,14:16}*C'/1000;
hip=[0,p.r+p.L]; knee=[k,p.r+z]; wheel=[0,p.r];
q=[hip; (hip+[p.h,0]+knee)/2; 0 0; (knee+wheel)/2; 0 0; wheel];
q(3,:)=q(2,:).*[-1,1];q(5,:)=q(4,:).*[-1,1];
ang=[0,-p.flex,180+p.flex,p.shin-180,-p.shin,0];
p.sid=[31 44 52 60 66 32]; p.m=zeros(6,1); p.com=zeros(6,3);
p.J=zeros(6,3); p.products=zeros(6,3);
p.center=top{1,14:16}*C'/1000; p.inertia=C*tensor(top{1,17:22})*C';
total=zeros(3); first=zeros(1,3);
for j=1:6
    a=ang(j); R=[cosd(a) -sind(a) 0;sind(a) cosd(a) 0;0 0 1];
    sel=s{j}; p.m(j)=sum(m(sel));
    c=m(sel)'*xyz(sel,:)/p.m(j);
    p.com(j,:)=(c-[q(j,:) 0])*R;
    J=zeros(3);
    for i=find(sel)'
        J=J+C*tensor(T{i,17:22})*C'+shift(m(i),xyz(i,:)-c);
    end
    local=R'*J*R;
    p.J(j,:)=diag(local)';
    p.products(j,:)=[local(2,3) local(3,1) local(1,2)];
    first=first+p.m(j)*c;
    total=total+J+shift(p.m(j),c-p.center);
end
assert(abs(sum(p.m)-p.mass)<1e-10 && norm(first/p.mass-p.center)<1e-10 && norm(total-p.inertia)<1e-10)
% 作者 sys_calc.m 的等效虚拟腿。用于 LQR，不改变物理模型的刚体划分。
legs=startsWith(id,["Upper","Lower"]); p.mp=sum(m(legs)); p.mw=p.m(6);
legCOM=m(legs)'*xyz(legs,1:2)/p.mp;
p.ratio=(legCOM(2)-p.r)/p.L;
p.Ip=sum(T{legs,20}+m(legs).*sum((xyz(legs,1:2)-legCOM).^2,2));
end

function J=tensor(t)
J=[t(1) t(2) t(3);t(2) t(4) t(5);t(3) t(5) t(6)];
end

function J=shift(m,d)
J=m*((d*d')*eye(3)-d'*d);
end
