function [h,s]=spatial_road(x,y,p)
% 左轮单侧障碍。两端余弦坡，顶面保持水平。
r=p.road; h=0; s=0;
if y<=0 || x<=r(1) || x>=r(4),return,end
if x>=r(2) && x<=r(3),h=p.bump;return,end
if x<r(2),a=r(1);b=r(2);else,a=r(4);b=r(3);end
t=pi*(x-a)/(b-a);
h=.5*p.bump*(1-cos(t));s=.5*p.bump*sin(t)*pi/(b-a);
end
