function wheel_plot(trace,S,out)
fig=figure('Visible','off','Color','w','Position',[0 0 1280 900]);
set(fig,'DefaultAxesFontName','微软雅黑','DefaultTextFontName','微软雅黑')
tl=tiledlayout(fig,4,2,'Padding','compact','TileSpacing','compact');
title(tl,'轮端架空实测与三维整车仿真','FontSize',18)
names=["左轮","右轮"];
m=S.p.wheel;
if m.maxU==923
    split=3.5; stop=7; label="反转验证";
else
    split=3; stop=4.5; label="扫频验证局部";
end
for i=1:2
    x=trace(i); nexttile
    plot(x.t,x.ref,'--','Color',[.4 .4 .4]);hold on
    set(gca,'ColorOrderIndex',1)
    plot(x.t,x.speed,x.t,x.model,'LineWidth',1);grid on;xlim([0 split])
    title(names(i)+"  ·  阶跃拟合");ylabel('速度 (rad/s)')
    legend('指令','轮板反馈','模型','Location','northeast','Orientation','horizontal')
end
for i=1:2
    x=trace(i); nexttile
    plot(x.t,x.ref,'--','Color',[.4 .4 .4]);hold on
    set(gca,'ColorOrderIndex',1)
    plot(x.t,x.speed,x.t,x.model,'LineWidth',1);grid on;xlim([split stop])
    title(sprintf('%s  ·  %s，整段 RMSE %.3f rad/s',names(i),label,m.rmse(i)))
    ylabel('速度 (rad/s)');xlabel('时间 (s)')
    if split==3,legend('指令','轮板反馈','模型','Location','southwest','Orientation','horizontal');end
end
nexttile([1 2]); plot(S.t,S.xRef,'k--',S.t,S.q(:,1),'LineWidth',1.4);grid on
title(sprintf('仅仿真  ·  轮端限幅 %d 计数、%d rad/s，整车 500 Hz，速度环 1 kHz',m.maxU,m.maxRef))
ylabel('纵向位置 (m)');legend('目标','仿真','Location','northeast','Orientation','horizontal')
nexttile;plot(S.t,rad2deg(S.q(:,4:6)));grid on;ylabel('角度 (°)');xlabel('时间 (s)')
legend('侧倾','俯仰','偏航','Orientation','horizontal')
nexttile;plot(S.t,S.wheel(:,9:10));grid on;ylabel('调制幅值 (计数)');xlabel('时间 (s)')
yline([67 -67],'k--','HandleVisibility','off')
legend('左轮','右轮','Orientation','horizontal')
exportgraphics(fig,fullfile(out,'wheel.png'),'Resolution',145)
close(fig)
end
