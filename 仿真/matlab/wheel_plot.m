function wheel_plot(trace,S,out)
fig=figure('Visible','off','Color','w','Position',[0 0 1280 900]);
set(fig,'DefaultAxesFontName','微软雅黑','DefaultTextFontName','微软雅黑')
tl=tiledlayout(fig,4,2,'Padding','compact','TileSpacing','compact');
title(tl,'轮端架空实测与三维整车仿真','FontSize',18)
names=["左轮","右轮"];
for i=1:2
    x=trace(i); nexttile
    plot(x.t,x.speed,x.t,x.model,'LineWidth',1);grid on;xlim([0 3])
    title(names(i)+"  ·  阶跃拟合");ylabel('速度 (rad/s)')
    legend('轮板反馈','模型','Location','southwest','Orientation','horizontal')
end
for i=1:2
    x=trace(i); nexttile
    plot(x.t,x.ref,'--','Color',[.4 .4 .4]);hold on
    plot(x.t,x.speed,x.t,x.model,'LineWidth',1);grid on;xlim([3 4.5])
    title(sprintf('%s  ·  扫频验证局部，整段 RMSE %.3f rad/s',names(i),S.p.wheel.rmse(i)))
    ylabel('速度 (rad/s)');xlabel('时间 (s)')
    legend('指令','轮板反馈','模型','Location','southwest','Orientation','horizontal')
end
nexttile([1 2]); plot(S.t,S.xRef,'k--',S.t,S.q(:,1),'LineWidth',1.4);grid on
title('仅仿真  ·  轮端限幅 400 计数、24 rad/s，整车 500 Hz，速度环 1 kHz')
ylabel('纵向位置 (m)');legend('目标','仿真','Location','northeast','Orientation','horizontal')
nexttile;plot(S.t,rad2deg(S.q(:,4:6)));grid on;ylabel('角度 (°)');xlabel('时间 (s)')
legend('侧倾','俯仰','偏航','Orientation','horizontal')
nexttile;plot(S.t,S.wheel(:,9:10));grid on;ylabel('调制幅值 (计数)');xlabel('时间 (s)')
yline([67 -67],'k--','HandleVisibility','off')
legend('左轮','右轮','Orientation','horizontal')
exportgraphics(fig,fullfile(out,'wheel.png'),'Resolution',145)
close(fig)
end
