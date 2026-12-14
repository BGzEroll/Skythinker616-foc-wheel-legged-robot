function R=vmc_replay(folder)
% 用实测关节增量扰动 75 mm 模型。虚拟力取自独立仿真，未标定机械零位或实机力矩。
if nargin==0,folder='输入/回稳/lqi07';end
s=readlines(fullfile(folder,'capture.log'));
j=sscanf(strjoin(extractAfter(s(startsWith(s,"J ")),"J ")," "),'%d',[7 Inf])';
j=j(j(:,1)>=5000 & j(:,2)==48 & j(:,3)==63,:);
p=spatial_params; L=.075; direction=[1;-1];
dx=-direction*p.h; r=hypot(dx,L);
a0=atan2(L,dx)-direction.*acos((p.a^2+r.^2-p.b^2)./(2*p.a*r));
angles=(j(:,4:7)-median(j(j(:,1)<6000,4:7))).*[-1 -1 1 1]*(2*pi/4096);
m=readmatrix('结果/回稳/vmc_check1.csv');
% 按时间顺序重采样模拟的正反平移、伸缩腿负载，只作映射交叉检查。
forces=interp1(m(:,1),m(:,[11 12 14 15]),linspace(0,12,size(j,1)));
R=zeros(2*size(j,1),6);
for n=1:size(j,1)
    q=zeros(12,1); q(3)=L+p.r;
    for k=1:2
        a=a0+angles(n,2*k-1:2*k)';
        knees=[p.h*direction+p.a*cos(a),p.a*sin(a)];
        e=knees(1,:)-knees(2,:);
        xy=mean(knees)+[-e(2) e(1)]*sqrt(p.b^2/(e*e')-.25);
        q((7:8)+3*(k-1))=xy';
    end
    [~,~,B]=spatial_dynamics(q,zeros(12,1),p);
    T=vmc_map(q,B);
    for k=1:2
        leg=(1:2)+3*(k-1); v=forces(n,2*k-1:2*k)';
        R(2*n-2+k,:)=[q(6+leg)' v' (T(leg,leg)*v)'];
    end
end
writematrix(R,'vmc_replay.csv')
disp([min(R); max(R)])
end
