function [I,u]=wheel_pi(m,I,e)
% 按轮计算条件积分，输出 Q8 调制幅值。
delta=min(m.maxDelta,max(-m.maxDelta,m.h*m.ki.*e));
candidate=min(m.maxI,max(-m.maxI,I+delta));
raw=m.kp.*e+candidate;
linear=abs(raw)<=m.maxU;
I(linear)=candidate(linear);
u=floor(256*min(m.maxU,max(-m.maxU,raw)))/256;
end
