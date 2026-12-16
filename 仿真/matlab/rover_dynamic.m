function rover_dynamic
% 依据实车控制拍号和视频接收时间复算动态片段。
src=fullfile('输入','动态操控');out=fullfile('结果','动态操控');
if ~isfolder(out),mkdir(out);end
read=@(name)readtable(fullfile(src,name+".csv"));
a=read("v180"); b=read("v181"); c=read("v182");
u=read("v180_vision"); v=read("v181_vision"); w=read("v182_vision");
f=figure('Visible','off','Position',[0 0 1220 850],'Color','white');
g=tiledlayout(3,2,'Padding','compact','TileSpacing','compact');
title(g,'带线实车动态操控  /  车载估计与俯视相机')
nexttile; hold on
for j=1:2
    if j==1,d=a;cam=u;t0=7.9;else,d=b;cam=v;t0=18.9;end
    k=d.t>=t0 & d.t<t0+6;
    t=d.t(k)-t0; x=d.x(k)-d.xref(find(k,1,'last'))+110;
    plot(t,x,'LineWidth',1.7)
    i=find(abs(x-110)>5,1,'last');
    s=cam.t>=t0-.42 & cam.t<t0+6;
    xy=[cam.x(s),cam.y(s)];ts=cam.t(s)-t0;
    xy=xy-mean(xy(ts<0,:),1);step=mean(xy(ts>=5.4,:),1);
    extra=max(xy*step'/norm(step))-norm(step);
    fprintf('v1.8.%d，越位 %.2f mm，进入 ±5 mm %.3f s，画面回摆 %.2f px\n',j-1,max(x)-110,t(i+1),extra)
end
yline(110,'--','HandleVisibility','off');xlim([0 4]);ylabel('里程 (mm)')
legend('v1.8.0','v1.8.1','Location','southeast');title('同向 110 mm 位移  ·  平移至相同起点')
nexttile
plot(b.t,[b.vref b.v],'LineWidth',1.4);xlim([61 66]);ylabel('速度 (mm/s)')
title('持续速度直接反向  ·  v1.8.1');legend('规划','估计','Location','southwest')
nexttile
heading(b,v,25,44.8,50,[23 52],'分两段转向  ·  v1.8.1')
nexttile
heading(c,w,11,22,30.8,[10 31],'一次转向再回正  ·  v1.8.2')
nexttile
plot(c.t,[c.xref c.x],'LineWidth',1.4);xlim([39 53]);ylabel('里程 (mm)')
title('升降中前进与后退  ·  v1.8.2');legend('规划','估计');xlabel('启动后时间 (s)')
nexttile
plot(c.t,[c.left c.right],'LineWidth',1.4);xlim([39 53]);ylabel('伸长量 (mm)')
title('行驶中差动调平  ·  v1.8.2');legend('左腿','右腿');xlabel('启动后时间 (s)')
for ax=reshape(findall(f,'Type','axes'),1,[])
    grid(ax,'on');ax.FontSize=11;
end
exportgraphics(f,fullfile(out,'实车.png'),'Resolution',134)
close(f)
end

function heading(d,cam,start,top,back,span,label)
angle=@(t)mean(cam.angle(abs(cam.t-t)<.52));
offset=angle(start);
fprintf('%s，俯视转角 %.2f°，返回 %.2f°\n',label,angle(top)-offset,angle(back)-offset)
plot(d.t,d.yawRef,'--',d.t,d.yaw,'LineWidth',1.6);hold on
plot(cam.t,cam.angle-offset,'.','MarkerSize',6)
xlim(span);ylabel('相对航向 (°)');title(label)
legend('规划','车载','俯视','Location','northwest')
end
