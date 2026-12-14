function coeff=joint_s5(folder,out)
% 右后关节无载静态励磁，角度单位均为度。命令按 foc.h 的 modulate 相位定义。
root=fileparts(mfilename('fullpath'));
if nargin<1,folder=fullfile(root,'输入','右后关节');end
if nargin<2,out=fullfile(root,'结果','右后关节');end
if ~isfolder(out),mkdir(out);end
s=readmatrix(fullfile(folder,'sweep.csv'));
assert(size(s,1)==2480 && all(s(4:end-2,6)==129))
raw=unwrap(s(:,4)*2*pi/4096)*180/pi;
span=mean(raw(149:200))-mean(raw(1289:1340));
fprintf('14 electrical turns: %.4f deg, ratio %.5f\n',span,14*360/span)
p=round(14*360/span);
names=["static","repeat","shift"];
for k=1:3
    d=readmatrix(fullfile(folder,names(k)+".csv"));
    assert(size(d,1)==4960 && all(d(4:end-2,6)==129))
    a=unwrap(d(:,4)*2*pi/4096)*180/pi;
    % 去掉端点，每个内部平台在正反向各取最后 13 个样本。
    j=(1:55)';
    f=240+j*40+(-12:0); r=2581+(56-j)*40+(-12:0);
    phase=d(f(:,1),2)*360/65536;
    assert(all(d(f(:,1),2)==d(r(:,1),2)))
    x(:,k)=(mean(a(f),2)+mean(a(r),2))/2;
    dev(:,k)=mod(-p*x(:,k)-phase+180,360)-180;
    jitter=std([a(f);a(r)],0,2);
    fprintf('%s jitter median %.4f deg, bidirectional gap %.4f deg\n',...
        names(k),median(jitter),mean(abs(mean(a(f),2)-mean(a(r),2))))
end
% 标定仅用第一组。另外两组改变励磁幅值或将阶梯相位错开 45 电角度。
basis=@(x)[ones(size(x)),sind(x*(1:4)),cosd(x*(1:4))];
coeff=basis(x(:,1))\dev(:,1);
% 与台架低位参考 3690 计数、174° 电角相减，输出 joint_phase.h 的 64 个节点。
rawDeg=(0:64:4032)'*360/4096;
delta=mod(-3690*360/4096*p-174-basis(rawDeg)*coeff+180,360)-180;
writematrix(reshape(round(delta*65536/360),8,[])',fullfile(out,'phase.csv'))
for k=1:3
    residual(:,k)=dev(:,k)-basis(x(:,k))*coeff;
    fprintf('%s fixed RMS %.3f compensated RMS %.3f max %.3f deg\n',names(k),...
        sqrt(mean((dev(:,k)-mean(dev(:,1))).^2)),sqrt(mean(residual(:,k).^2)),max(abs(residual(:,k))))
end
disp(coeff')
fig=figure('Visible','off','Color','w','Position',[0 0 1080 780]);
t=tiledlayout(3,1,'Padding','compact','TileSpacing','compact');
title(t,'右后关节 S5  /  空载磁场跟随与角度标定','FontName','Microsoft YaHei','FontSize',17,'FontWeight','bold')
nexttile; plot(s(:,1)*1e-6,[s(:,2)*360/65536/p,mean(raw(149:200))-raw],'LineWidth',1.6)
ylabel('机械角度 (°)');xlabel('时间 (s)');legend('磁场角度 ÷ 14','编码器反向位移','Location','northwest')
nexttile; hold on
plot(mod(x,360),dev,'.','MarkerSize',12)
u=(0:360)'; plot(u,basis(u)*coeff,'k-','LineWidth',1.2)
ylabel('等效电角偏差 (°)');legend('1.80 V 标定','1.245 V 复测','1.50 V 错位验证','四阶谐波拟合','Location','southoutside','Orientation','horizontal')
xlim([0 360])
nexttile; hold on; yline(0,'Color',[.6 .6 .6])
plot(mod(x,360),residual,'.','MarkerSize',12);ylabel('补偿后电角残差 (°)');xlabel('AS5600 原始机械角 (°)');xlim([0 360])
set(findall(fig,'-property','FontName'),'FontName','Microsoft YaHei')
set(findall(fig,'Type','axes'),'XGrid','on','YGrid','on','FontSize',11)
exportgraphics(fig,fullfile(out,'joint_s5.png'),'Resolution',140);close(fig)
end
