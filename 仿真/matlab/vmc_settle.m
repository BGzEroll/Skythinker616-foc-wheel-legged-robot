function S=vmc_settle(weights,h,m,stress)
% 11 刚体、双五杆、轮板速度环。支撑力/摆矩经虚功映射，关节力矩为仿真假设。
if nargin<3,[m,~]=fit_fast("fine");end
if nargin<2,h=.0005;end
if nargin<1,weights=[40 6 70 70 4];end
if nargin<4,stress=[0 0 0 75 1];end
m.pitch=.5;
L=stress(4)/1000;
m.delay=stress(5)*.001;
m.bench=struct('height',L+[-.003 0 .006],'limit',.22,'profile',@(t)profile(t,L),...
    'weights',weights,'gain',stress(1),'lag',stress(2)*.001,'friction',stress(3)*.001);
S=run_spatial(h,12,m);
x=mean([S.left(:,1),S.right(:,1)],2);
data=[S.t S.xRef x S.q(:,1) rad2deg(S.q(:,4:6)) S.target S.q(:,[8 11]) S.virtual S.tau S.left(:,5) S.right(:,5)];
writematrix(data(1:round(.01/h):end,:),'vmc_low.csv')
fprintf('peak pitch %.3f, end x %.3f mm, leg err %.3f mm, torque %.5f Nm\n',max(abs(data(:,6))),x(end)*1000,...
    1000*max(abs(S.target-S.q(:,[8 11])),[],'all'),max(abs(S.tau(:,[1 2 4 5])),[],'all'))
end

function [x,v,L]=profile(t,length0)
x=zeros(size(t));v=x;L=length0+x;
for k=1:4
    h=.75;d=[1 -1 -1 1]*.006;
    u=min(1,max(0,(t-(2*k-1))/h));
    x=x+d(k)*u.^3.*(10+u.*(-15+6*u));
    v=v+d(k)*30*u.^2.*(1-u).^2/h;
end
for k=1:2
    u=min(1,max(0,(t-7.5-1.5*k)/.55));
    L=L+(-1)^(k+1)*.003*u.^3.*(10+u.*(-15+6*u));
end
end
