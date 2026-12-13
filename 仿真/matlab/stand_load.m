function stand_load(with_battery)
% 两侧腿形相同，纯滚动静平衡。轮轴坐标为车体向前 x、向下 L。
if nargin==0,with_battery=true;end
p=spatial_params;
if ~with_battery
    % 仅静态重力计算，去掉整车 CAD 中的电池组件，保留其余零件。
    T=readtable(fullfile(fileparts(mfilename('fullpath')),'输入','inertia.csv'),...
        'VariableNamingRule','preserve','TextType','string','Encoding','UTF-8');
    row=find(T{:,3}=="Power");
    m=T{row,4}/1000;
    p.mass=p.mass-m;
    p.arm(:,1)=(p.m(1)*p.arm(:,1)-m*(T{row,14:16}'/1000-p.ref))/(p.m(1)-m);
    p.m(1)=p.m(1)-m;
end
fprintf('mass %.4f kg, each normal %.4f N\n',p.mass,p.mass*p.g/2)
for L=[.070 .075 .080 .084 p.L .120 .123 .135 .140 .145 .148 .150 .151 .152]
    offsets=0;
    if L>=p.L && L<=.123,offsets=[-.020 -.015 0 .015 .020];end
    for x=offsets
        t=fzero(@(t) residual(p,L,x,t),[-.5 .5]);
        [~,tau]=residual(p,L,x,t);
        fprintf('L %.2f x %+5.1f mm pitch %+.3f deg torque %+7.4f %+7.4f %+7.4f %+7.4f Nm\n',...
            L*1000,x*1000,rad2deg(t),tau)
    end
end
end

function [moment,tau]=residual(p,L,x,t)
s=sin(t);c=cos(t);
q=zeros(12,1); q([7 10])=x;q([8 11])=L;q(5)=t;
q(3)=p.r+x*s+L*c+.001; % 分离接触模型，显式施加静态法向力
[~,f,B]=spatial_dynamics(q,zeros(12,1),p);
N=p.mass*p.g/2;
moment=f(5)-2*N*(x*c-L*s);
if nargout>1
    rows=[7 8 10 11];
    tau=B(rows,[1 2 4 5])\(N*[s;c;s;c]-f(rows));
end
end
