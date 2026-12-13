function draw_course(T)
f=figure('Tag','SkyReport','Name','轮腿车 | 障碍往返数据','NumberTitle','off','Color','w',...
    'WindowStyle','normal','Position',[62 76 1100 715]);
movegui(f,'center')
t=T.t; navy=[.09 .18 .29]; teal=[.00 .48 .51]; orange=[.88 .35 .13]; blue=[.15 .37 .77];
g=tiledlayout(f,3,2,'Padding','compact','TileSpacing','compact');
title(g,'轮腿车    /    下蹲穿梁与双向爬坡','FontSize',17,'Color',navy)
subtitle(g,sprintf('横梁下最小净空 %.1f mm    ·    最大俯仰 %.2f°    ·    终点偏差 %+.1f mm',...
    min(T.gateGap)*1000,max(abs(T.pitchDeg)),T.travel(end)*1000),'FontSize',11)
ax=nexttile(g);
plot(ax,t,T.speed,'Color',blue,'LineWidth',1.6);hold(ax,'on')
plot(ax,t,T.target,'--','Color',orange,'LineWidth',1.2);
legend(ax,{'轮轴','指令'},'Location','northeast','Box','off')
style(ax,'前进与倒车','m/s')
ax=nexttile(g);
plot(ax,t,1000*T.length,'Color',teal,'LineWidth',1.7);hold(ax,'on')
plot(ax,t,1000*T.legTarget,'--','Color',orange,'LineWidth',1.2);
legend(ax,{'实际腿长','指令'},'Location','southeast','Box','off')
style(ax,'虚拟腿长','mm')
ax=nexttile(g);
plot(ax,t,1000*T.travel,'Color',blue,'LineWidth',1.7);
c=course_spec;
yline(ax,1000*c.gate,':','横梁');yline(ax,1000*mean(c.road(:,1)),':','坡台');
style(ax,'轮轴位置','mm')
ax=nexttile(g);
plot(ax,t,1000*T.gateGap,'Color',teal,'LineWidth',1.8);
yline(ax,0,'--','横梁下缘','Color',orange);ylim(ax,[min(-2,min(T.gateGap)*1000-1) max(T.gateGap)*1000+2]);
style(ax,'横梁下净空（仅在重叠时计算）','mm')
ax=nexttile(g);
plot(ax,t,T.pitchDeg,'Color',blue,'LineWidth',1.6);
style(ax,'机身俯仰角','度');xlabel(ax,'时间 / s')
ax=nexttile(g);
plot(ax,t,1000*(T.axleY-.0325),'Color',orange,'LineWidth',1.6);hold(ax,'on')
plot(ax,t,1000*(T.bodyY-.0325-.108),'Color',teal,'LineWidth',1.6);
legend(ax,{'轮轴（相对 32.5 mm）','髋部（相对 140.5 mm）'},'Location','south','Box','off')
style(ax,'坡台前后高度变化','mm');xlabel(ax,'时间 / s')
drawnow
exportgraphics(f,fullfile(fileparts(fileparts(mfilename('fullpath'))),'预览','course_response.png'),'Resolution',145,'BackgroundColor','white')
    function style(a,label,unit)
        grid(a,'on');a.Box='off';a.XLim=[0 t(end)];a.XTick=0:2:t(end);
        a.GridAlpha=.11;a.XColor=navy;a.YColor=navy;a.FontSize=10;
        title(a,label,'Color',navy,'FontSize',12);ylabel(a,unit);
    end
end
