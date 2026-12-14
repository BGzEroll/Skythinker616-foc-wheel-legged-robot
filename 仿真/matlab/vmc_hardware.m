function vmc_hardware
% 在仿真/matlab 下运行。腿长是相对各次动作起点的五杆正解估计。
root=fullfile("输入","VMC实机");
leg=@(id) readmatrix(fullfile(root,id,"vmc.csv"));
a=leg("joint07"); b=leg("combined02"); c=leg("combined03");
s=readlines(fullfile(root,"combined03","capture.log"));
z=sscanf(strjoin(extractAfter(s(startsWith(s,"T ")),"T ")," "),'%d',[7 Inf])';
navy=[.08 .19 .32]; teal=[0 .50 .46]; orange=[.85 .32 .08];
f=figure('Visible','off','Position',[60 60 1170 730],'Color','w');
set(f,'DefaultAxesFontName','Microsoft YaHei','DefaultTextFontName','Microsoft YaHei',...
    'DefaultAxesFontSize',11,'DefaultAxesXColor',navy,'DefaultAxesYColor',navy);
g=tiledlayout(f,2,2,'TileSpacing','compact','Padding','compact');
title(g,"四关节 VMC 实车测试   /   编码器估算相对腿长，IMU 测量俯仰",'FontName','Microsoft YaHei','FontSize',17)
nexttile
im=rot90(imread(fullfile(root,"combined03","left.jpg")),2);
image(im(125:680,360:1460,:));axis image off
title('联合测试 03   /   左侧实拍，主机发令后 13.66 s')
nexttile
curves(a,0);ylim([-.25 1.82]);xlim([0 3.2])
title('关节测试 07   /   轮板禁驱动，指令 1.50 mm')
legend('目标','左腿','右腿','Location','south','Orientation','horizontal','FontName','Microsoft YaHei')
nexttile
curves(c,12);plot(b(:,1)/500-12,mean(b(:,3:4),2)/1000,'Color',[.46 .49 .55],'LineWidth',1.2)
xlim([0 3.2]);ylim([-.14 .65]);title('双轮平衡中伸缩   /   指令 0.45 mm')
legend('目标','03 左腿','03 右腿','02 两腿均值','Location','north','Orientation','horizontal','FontName','Microsoft YaHei')
nexttile
plot(z(:,1)/500,z(:,2)/100,'Color',navy,'LineWidth',1.3);grid on
xline(12,'--','开始','Color',teal);xline(15.2,'--','结束','Color',teal)
xlim([10 21]);ylim([4 4.7]);title('联合测试 03   /   伸缩前后俯仰角')
xlabel('本次运行时间 (s)');ylabel('俯仰角 (°)')
exportgraphics(f,fullfile("结果","回稳","vmc_hardware.png"),'Resolution',130)
close(f)
    function curves(v,t0)
        t=v(:,1)/500-t0;
        plot(t,v(:,2)/1000,'--','Color',navy,'LineWidth',1.6);hold on
        plot(t,v(:,3)/1000,'Color',teal,'LineWidth',1.45)
        plot(t,v(:,4)/1000,'Color',orange,'LineWidth',1.2);grid on
        ylabel('相对伸长 (mm)');xlabel('伸缩序列时间 (s)')
    end
end
