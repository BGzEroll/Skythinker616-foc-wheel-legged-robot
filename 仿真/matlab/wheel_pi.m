function [I,u]=wheel_pi(m,I,e)
% v1.2.0、v1.3.0 条件积分，输出 Q8 调制幅值。
candidate=min(m.maxI,max(-m.maxI,I+m.h*m.ki*e));
raw=m.kp*e+candidate;
linear=abs(raw)<=m.maxU;
I(linear)=candidate(linear);
u=floor(256*min(m.maxU,max(-m.maxU,raw)))/256;
end
