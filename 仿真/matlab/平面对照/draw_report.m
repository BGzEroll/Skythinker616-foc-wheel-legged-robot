function draw_report(T)
f=figure('Tag','SkyReport','Name','轮腿车 | 平衡、起步与停车','NumberTitle','off','Color','w',...
    'WindowStyle','normal','Position',[62 76 1100 715]);
movegui(f,'center')
t=T.t; navy=[.09 .18 .29]; teal=[.00 .48 .51]; orange=[.88 .35 .13]; blue=[.15 .37 .77];
g=tiledlayout(f,3,2,'Padding','compact','TileSpacing','compact');
title(g,'轮腿车     /     平面五连杆闭环响应','FontSize',17,'Color',navy)
subtitle(g,'初始俯仰 2°     ·     1 s 起步     ·     3 s 停车     ·     控制周期 5 ms','FontSize',11)
ax=nexttile(g);
plot(ax,t,T.speed,'Color',blue,'LineWidth',1.7);hold(ax,'on')
stairs(ax,t,T.target,'--','Color',orange,'LineWidth',1.2);
legend(ax,{'轮轴速度','指令'},'Location','northeast','Box','off')
style(ax,'纵向速度','m/s')
ax=nexttile(g);
plot(ax,t,T.pitchDeg,'Color',teal,'LineWidth',1.7);
style(ax,'机身俯仰角','度')
ax=nexttile(g);plot(ax,t,1000*T.travel,'Color',blue,'LineWidth',1.8);
style(ax,'轮轴净位移','mm')
ax=nexttile(g);plot(ax,t,1000*T.length,'Color',teal,'LineWidth',1.7);hold(ax,'on')
yline(ax,1000*T.length(1),'--','Color',navy)
style(ax,'虚拟腿长','mm')
ax=nexttile(g);
plot(ax,t,T.hipFront,'Color',blue,'LineWidth',1.5);hold(ax,'on')
plot(ax,t,T.hipRear,'Color',orange,'LineWidth',1.5)
legend(ax,{'前髋','后髋'},'Location','east','Box','off')
style(ax,'髋关节扭矩 · 左右合计','N·m')
xlabel(ax,'时间 / s')
ax=nexttile(g);plot(ax,t,T.wheel,'Color',teal,'LineWidth',1.5)
style(ax,'轮端扭矩 · 左右合计','N·m')
xlabel(ax,'时间 / s')
drawnow
exportgraphics(f,fullfile(fileparts(fileparts(mfilename('fullpath'))),'预览','response.png'),'Resolution',145,'BackgroundColor','white')
    function style(a,label,unit)
        grid(a,'on');box(a,'off');xlim(a,[0 5]);a.XTick=0:5;
        a.GridAlpha=.11;a.XColor=navy;a.YColor=navy;
        a.FontName='Microsoft YaHei';a.FontSize=10;
        title(a,label,'Color',navy,'FontSize',12);
        ylabel(a,unit);
        xline(a,[1 3],':','Color',[.6 .66 .72],'HandleVisibility','off');
    end
end
