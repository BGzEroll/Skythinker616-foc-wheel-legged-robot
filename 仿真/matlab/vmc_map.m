function T=vmc_map(q,B)
% 两侧输入均为虚拟腿摆动力矩、轴向推力、轮速。轮通道保持原单位。
% u 向前，d 向下，phi=atan2(u,d)，正力使腿伸长。
T=eye(6);
for k=[0 3]
    xy=[7 8]+k; hip=[1 2]+k;
    u=q(xy(1)); d=q(xy(2)); L=hypot(u,d);
    J=[d/L^2 -u/L^2; u/L d/L];
    T(hip,hip)=B(xy,hip)\J';
end
end
