function settle_figures(run)
% 从随仓库保存的测量、仿真表重画图。时间零点为主机 GO，视频未作相位校正。
if nargin==0,run="lqi08";end
in=fullfile("输入","回稳",run); out=fullfile("结果","回稳");
z=readmatrix(fullfile(in,"settle.csv"));
v=readmatrix(fullfile(in,"camera.csv"));
navy=[.08 .19 .32]; teal=[0 .50 .46]; orange=[.85 .32 .08];
t=z(:,1); tx=v(:,1); finish=round(t(end));
x=z(:,2)-mean(z(t>=10.5&t<12,2));
y=(v(:,3)-median(v(tx>=10.5&tx<12,3),'omitnan'))*27.5/median(v(:,5),'omitnan');
f=figure('Visible','off','Position',[60 60 1130 790],'Color','w');
set(f,'DefaultAxesFontName','Microsoft YaHei','DefaultTextFontName','Microsoft YaHei',...
    'DefaultAxesFontSize',11,'DefaultAxesXColor',navy,'DefaultAxesYColor',navy);
g=tiledlayout(f,3,1,'TileSpacing','compact','Padding','compact');
title(g,"双轮实测  /  小位移往返和停车保持     "+run,'FontName','Microsoft YaHei','FontSize',17)
a=nexttile;
plot(t,z(:,8),'--','Color',navy,'LineWidth',1.45);hold on
plot(t,x,'Color',teal,'LineWidth',1.2)
plot(tx,y,'.','Color',orange,'MarkerSize',5)
xlim([10 finish]);ylabel('相对位置 (mm)');grid on
legend('指令','双轮编码器与俯仰','左侧相机轮心','Location','northeast','Orientation','horizontal','FontName','Microsoft YaHei')
ylim([-11 12]);title('以首个动作前 1.5 秒为原点','HorizontalAlignment','center')
nexttile;plot(t,z(:,3),'Color',navy);xlim(a.XLim);grid on;ylabel('俯仰角 (°)')
title('静止参考角为零，平衡姿态随状态改变')
nexttile;plot(t,x,'Color',teal,'LineWidth',1.2);hold on;plot(tx,y,'.','Color',orange,'MarkerSize',8)
grid on;xlim([finish-20 finish]);ylabel('相对位置 (mm)');xlabel('时间 (s)')
ylim padded;title('最后 20 秒放大图');yline(0,'--','Color',navy)
exportgraphics(f,fullfile(out,run+".png"),'Resolution',130)
close(f)
end
