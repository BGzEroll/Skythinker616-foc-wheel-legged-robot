function vmc_stroke
root=fullfile("输入","VMC实机");
out=fullfile("结果","回稳");
leg=@(id) readmatrix(fullfile(root,id,"vmc.csv"));
d=leg("wide02"); v=leg("wide04"); x=leg("wide05"); x=x(x(:,1)<=5560,:);
navy=[.08 .19 .32]; teal=[0 .50 .46]; orange=[.85 .32 .08]; gray=[.46 .49 .55];
f=figure('Visible','off','Position',[60 60 1200 790],'Color','w');
set(f,'DefaultAxesFontName','Microsoft YaHei','DefaultTextFontName','Microsoft YaHei',...
    'DefaultAxesFontSize',11,'DefaultAxesXColor',navy,'DefaultAxesYColor',navy);
g=tiledlayout(f,3,6,'TileSpacing','compact','Padding','compact');
title(g,"双轮平衡中的带载伸缩   /   实车编码器与 IMU",'FontName','Microsoft YaHei','FontSize',17)
names=["start" "high" "end"]; labels=["低位" "伸长 20 mm" "回收"];
for k=1:3
    nexttile([1 2]); im=rot90(imread(fullfile(root,"wide04",names(k)+".jpg")),2);
    image(im(86:662,415:1350,:));axis image off; title(labels(k))
end
nexttile([1 3]);legs(v);plot(tm(d),mean(d(:,3:4),2)/1000,'Color',gray,'LineWidth',1.2);
ylim([-1 25]);xlim([0 6]);title('20 mm 往返   /   新旧帧对比')
legend('目标','左腿','右腿','旧帧均值','Location','north','Orientation','horizontal','FontName','Microsoft YaHei')
nexttile([1 3]);legs(x);xlim([0 3.15]);title('42 mm 试验   /   未完成，截至失稳前最后一条出力记录')
nexttile([1 3]);plot(tm(v),v(:,9)/100,'Color',teal,'LineWidth',1.3);grid on
xlim([0 6]);ylabel('俯仰角 (°)');xlabel('伸缩序列时间 (s)');title('20 mm 往返期间的俯仰')
nexttile([1 3]);yyaxis left
plot(tm(x),max(abs(x(:,5:8)),[],2)/1000,'LineWidth',1.15);ylabel('四路最大指令 (V)');ylim([0 5.3])
yyaxis right;plot(tm(x),x(:,9)/100,'LineWidth',1.3);ylabel('俯仰角 (°)');grid on
xlim([0 3.15]);xlabel('伸缩序列时间 (s)');title('42 mm 试验   /   关节指令触顶后摆幅增大')
exportgraphics(f,fullfile(out,'vmc_stroke.png'),'Resolution',125);close(f)
    function legs(z)
        plot(tm(z),z(:,2)/1000,'--','Color',navy,'LineWidth',1.9);hold on
        plot(tm(z),z(:,3)/1000,'Color',teal,'LineWidth',1.35)
        plot(tm(z),z(:,4)/1000,'Color',orange,'LineWidth',1.15);grid on
        ylabel('相对伸长 (mm)');xlabel('伸缩序列时间 (s)')
    end
end
function t=tm(v)
t=(v(:,1)-4000)/500;
end
