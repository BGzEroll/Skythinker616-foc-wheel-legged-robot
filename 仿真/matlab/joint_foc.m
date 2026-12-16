function joint_foc
% v1.7.0 同一轮 RAM 联调，时间来自 500 Hz 拍号，长度由编码器和五杆正解计算。
log=readlines(fullfile('输入','关节本地FOC','capture.log'));
out=fullfile('结果','关节本地FOC');
if ~isfolder(out),mkdir(out);end
s=rows(log,"STROKE"); v=rows(log,"V"); f=rows(log,"F"); q=rows(log,"Q");
tim=rows(log,"TIM2"); enc=rows(log,"ENCODER");
assert(any(log=="OFF 0 15 0 48") && any(startsWith(log,"STOP 7444 1 1 ")))
assert(rows(log,"RETURNED")==s(2)+s(4))
flat=v(:,1)>=s(2)+s(3)+250 & v(:,1)<s(2)+s(4)-s(3)-250;
mm=v(:,3:4)/1000;
fprintf('平台 %.3f / %.3f mm，峰值 %.3f / %.3f mm，最大差 %.3f mm\n',...
    mean(mm(flat,:)),max(mm),max(abs(diff(mm,1,2))))
last=tim(end-17:end,:);
write=last(last(:,2)==2,3);
isr=last(last(:,2)==9,3);
isr([3 6])=last(last(:,2)==2 & ismember(last(:,1),[3 6]),4);
miss=last(last(:,2)==1,4)-tim(find(tim(:,2)==1,6),4);
T=table((1:6)',write,isr,write/64,20-write/64,miss,enc(7:12,2)-enc(1:6,2),...
    'VariableNames',{'slot','writeCycles','isrCycles','write_us','margin_us','misses','encoderErrors'});
disp(T);writetable(T,fullfile(out,'timing.csv'))

fig=figure('Visible','off','Color','w','Position',[0 0 1100 740]);
set(fig,'DefaultAxesFontName','微软雅黑','DefaultTextFontName','微软雅黑')
tl=tiledlayout(fig,3,1,'Padding','compact','TileSpacing','compact');
title(tl,'v1.7.0  ·  关节本地换相实测   /   500 Hz 联合指令，20 kHz 电压 FOC')
nexttile; hold on
plot(f(:,1)/500,f(:,2)/100,'.','MarkerSize',6)
plot(q(:,1)/500,q(:,4)/100,'LineWidth',1.3)
xlim([0 7444/500]);ylim([-5 16]);grid on;ylabel('俯仰角 (°)');xlabel('时间 (s)')
xline([1.184 3.08 6.158 11.082 11.808],':',{'双轮纠偏','双轮支撑','升降开始','回零','停车'},...
 'LabelOrientation','horizontal','HandleVisibility','off');
nexttile; hold on
plot(v(:,1)/500,v(:,2)/1000,'k--','LineWidth',1.3)
plot(v(:,1)/500,mm,'LineWidth',1.1)
legend('目标','左腿','右腿','Location','south');grid on
ylabel('相对伸长 (mm)');xlim(v([1 end],1)/500)
nexttile
plot(v(:,1)/500,v(:,5:8)/1000,'LineWidth',1.1)
legend('S1','S2','S4','S5','Location','southoutside','Orientation','horizontal');grid on
ylabel('名义 Uq (V)');xlabel('时间 (s)');xlim(v([1 end],1)/500)
exportgraphics(fig,fullfile(out,'cycle.png'),'Resolution',130)
close(fig)
end

function a=rows(lines,tag)
a=str2double(split(extractAfter(lines(startsWith(lines,tag+" ")),strlength(tag)+1)));
end
