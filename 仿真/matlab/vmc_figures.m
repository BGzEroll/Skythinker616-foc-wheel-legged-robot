function vmc_figures
out=fullfile("结果","回稳");
b=readmatrix(fullfile(out,"vmc_case1.csv"));
z=readmatrix(fullfile(out,"vmc_check1.csv"));
v=readmatrix(fullfile(out,"vmc_check10.csv"));
navy=[.08 .19 .32]; teal=[0 .50 .46]; orange=[.85 .32 .08];
t=z(:,1);
f=figure('Visible','off','Position',[60 60 1070 760],'Color','w');
set(f,'DefaultAxesFontName','Microsoft YaHei','DefaultTextFontName','Microsoft YaHei',...
    'DefaultAxesFontSize',11,'DefaultAxesXColor',navy,'DefaultAxesYColor',navy);
g=tiledlayout(f,3,1,'TileSpacing','compact','Padding','compact');
title(g,'整车 VMC 仿真  /  75 mm 腿长起步与双腿同步伸缩','FontName','Microsoft YaHei','FontSize',17)
nexttile
plot(t,z(:,2)*1000,'--','Color',navy,'LineWidth',1.4);hold on
plot(t,b(:,3)*1000,'Color',orange);plot(t,z(:,3)*1000,'Color',teal,'LineWidth',1.5)
ylabel('轮轴位置 (mm)');grid on;ylim([-8 9])
legend('指令','原权重','调整后','Location','northeast','Orientation','horizontal','FontName','Microsoft YaHei')
nexttile;plot(t,1000*(b(:,3)-b(:,2)),'Color',orange); hold on
plot(t,1000*(z(:,3)-z(:,2)),'Color',teal,'LineWidth',1.5);grid on
ylabel('位置误差 (mm)');title('前后两次回零及伸缩腿期间的误差')
nexttile;plot(t,1000*z(:,8),'--','Color',navy,'LineWidth',1.5);hold on
plot(t,1000*z(:,9),'Color',teal,'LineWidth',1.5)
plot(t,1000*v(:,9),'Color',orange);grid on;xlim([8.6 12]);ylim([74.5 79.2])
legend('指令','左腿标称','左腿含增益、滞后及摩擦扰动','Location','northwest','Orientation','horizontal','FontName','Microsoft YaHei')
ylabel('竖直腿长 (mm)');xlabel('时间 (s)')
exportgraphics(f,fullfile(out,"vmc.png"),'Resolution',130);close(f)
end
