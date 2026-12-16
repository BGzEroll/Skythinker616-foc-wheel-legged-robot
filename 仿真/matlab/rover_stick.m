function rover_stick
% 比较同一摇杆幅度和反拨节奏下的实测片段。v1.8.2 仅有主机时间估计。
src=fullfile('输入','摇杆');out=fullfile('结果','摇杆');
if ~isfolder(out),mkdir(out);end
names=["v182" "v190" "v191" "v192"];
stats=[];
for j=1:numel(names)
    d=readtable(fullfile(src,names(j)+".csv"));
    for k=1:2
        s=d(d.part==k,:);
        flips=find(s.inputV(1:end-1).*s.inputV(2:end)<0)+1;
        lag=nan(size(flips));
        for i=1:numel(flips)
            idx=flips(i);
            hit=find(s.t>=s.t(idx) & s.speed*s.inputV(idx)>=0,1);
            if ~isempty(hit),lag(i)=s.t(hit)-s.t(idx);end
        end
        stats(end+1,:)=[str2double(extractAfter(names(j),1)) max(abs(s.inputV)) numel(flips) ...
            1000*median(lag) sqrt(mean(s.pitch.^2)) max(abs(s.pitch)) max(abs(s.roll)) max(abs(s.speed))];
    end
    if j==1,old=d;end
end
writetable(array2table(stats,'VariableNames',{'version','amplitude','flips','medianZeroMs',...
    'rmsPitch','peakPitch','peakRoll','peakSpeed'}),fullfile(out,'compare.csv'))
f=figure('Visible','off','Position',[0 0 1340 925],'Color','white');
g=tiledlayout(3,2,'Padding','compact','TileSpacing','compact');
title(g,'实车摇杆跟随  /  纵向速度、姿态与复合输入')
for k=1:2
    s=d(d.part==k,:);o=old(old.part==k,:);
    t=s.t-s.t(find(s.inputV,1));t0=o.t-o.t(find(o.inputV,1));
    nexttile(k)
    plot(t,[s.inputV s.shaped s.speed],'LineWidth',1.3)
    legend('杆量映射','整形参考','车载估计','Orientation','horizontal','Location','southoutside')
    title(sprintf('v1.9.2   ·   ±%d mm/s，间隔 %.2f s',max(abs(s.inputV)),1.04-.36*(k-1)))
    ylabel('速度 (mm/s)');xlim([0 max(t)])
    nexttile(k+2)
    plot(t0,o.pitch,':','LineWidth',1.5);hold on;plot(t,s.pitch,'LineWidth',1.3)
    legend('v1.8.2 快照','v1.9.2 同拍记录','Orientation','horizontal','Location','southoutside')
    ylabel('俯仰 (°)');xlabel('首条非零指令后 (s)');xlim([0 max(t)])
end
s=d(d.part==3,:);
nexttile(5)
plot(s.t,[s.inputV s.speed s.inputW s.yawRate],'LineWidth',1.15)
legend('速度输入','实际估计','转向输入','陀螺角速度','Orientation','horizontal','Location','southoutside')
ylabel('mm/s 与 °/s');xlabel('启动后 (s)');title('双轴连续变杆  ·  扰动前')
nexttile(6)
yyaxis left
plot(s.t,[s.pitch s.roll],'LineWidth',1.3);ylabel('姿态 (°)')
yyaxis right
plot(s.t,s.height,'LineWidth',1.5);ylabel('伸长 (mm)')
legend('俯仰','横滚','左右平均伸长','Orientation','horizontal','Location','southoutside')
xlabel('启动后 (s)');title('行进中调平和升降')
for ax=reshape(findall(f,'Type','axes'),1,[])
    grid(ax,'on');ax.FontSize=11;
end
exportgraphics(f,fullfile(out,'跟随.png'),'Resolution',128)
close(f)
end
