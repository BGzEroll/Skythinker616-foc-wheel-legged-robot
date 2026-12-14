function level_report
% 从实车状态快照重算。目标变化的时间精度受 20 Hz 发布和 HTTP 采样影响。
folder=fullfile('输入','主动调平');
T=readtable(fullfile(folder,'pulse.csv'));
idx=find([false;diff(T.target)~=0] & T.target>0);
assert(numel(idx)==4)
starts=(T.ticks(idx)-1)/500+1030/500+3.5;
starts(1)=(2592+149+1030+1750)/500;
fig=figure('Visible','off','Color','white','Position',[10 10 1100 630]);
tiledlayout(2,2,'TileSpacing','compact');
res=[];
for j=1:4
    nexttile
    for k=mod(j-1,2)+[1 3]
        x=(T.ticks-1)/500-starts(k);m=x>=-1.5 & x<=6.2;
        y=T.pitch;
        if j>=3, y=T.roll; end
        plot(x(m),y(m),'LineWidth',1.5)
        hold on
        if j<=2
            stats=@(a,b) mean(abs([T.pitch(x>=a & x<b) T.roll(x>=a & x<b)]),1);
            res(end+1,:)=[T.target(idx(k)) T.level(idx(k)) stats(-1.4,-.2) stats(2.2,3.1) stats(5.1,6.1)]; %#ok<AGROW>
        end
    end
    xline([0 3.5],'--','HandleVisibility','off')
    grid on
    xlim([-1.5 6.2])
    labels=["俯仰 (°)" "横滚 (°)"];
    ylabel(labels(1+(j>2)));xlabel('相对扰动起点 (s)')
    title(sprintf('伸长 %d mm',T.target(idx(j))))
    legend('主动调平','关闭调平','Location','best')
end
sgtitle('实车关节扰动与撤除 · 虚线间为注入时段')
output=fullfile('结果','回稳');
exportgraphics(fig,fullfile(output,'level.png'),'Resolution',135);
close(fig)
disp(res)
writetable(array2table(res,'VariableNames',{'mm','enabled','beforePitch','beforeRoll','heldPitch','heldRoll','afterPitch','afterRoll'}),fullfile(output,'level_test.csv'))

T=readtable(fullfile(folder,'final.csv'));
assert(T.off(end)==1 && T.enabled(end)==0 && T.phase(end)==0)
assert(all(T.overruns==0) && max(T.mean_peak_rad_s)<=2.50)
T=T(T.phase==3,:);
k=find([true;diff(T.target)~=0 | diff(T.level)~=0]);
ends=[k(2:end)-1;height(T)];
res=[];
for i=1:numel(k)
    m=k(i):ends(i);
    m=m(T.t(m)>T.t(ends(i))-2);
    res(end+1,:)=[T.t(k(i)) T.t(ends(i)) T.target(k(i)) T.level(k(i)) ...
        mean(T.left_mm(m)) mean(T.right_mm(m)) mean(abs(T.pitch(m))) mean(abs(T.roll(m))) ...
        std(T.wheel(m),1)]; %#ok<AGROW>
end
writetable(array2table(res,'VariableNames',{'start_s','end_s','mm','on','left_mm','right_mm','pitch_mae','roll_mae','wheel_sd'}),fullfile(output,'level_travel.csv'))

% 窗口取自这次现场手压记录。没有测力传感器，不能用摆角曲线推断手的作用力。
m=T.t>=194 & T.t<239;
x=T.t(m);
fig=figure('Visible','off','Color','white','Position',[20 20 1120 680]);
tiledlayout(3,1,'TileSpacing','compact')
nexttile
plot(x,[T.pitch(m) T.roll(m)],'LineWidth',1.4)
legend('俯仰','横滚','Location','northwest'); ylabel('姿态 (°)')
grid on; xlim([194 239])
nexttile
plot(x,[T.trim_deg(m) T.swing_deg(m)],'LineWidth',1.4)
yline(-rad2deg(.11),'--','原修正下限','HandleVisibility','off')
legend('指令','实测','Location','northwest'); ylabel('公共摆角 (°)')
grid on; xlim([194 239])
nexttile
plot(x,T.diff_mm(m),'LineWidth',1.4)
yline(5.5,'--','差动上限')
ylabel('单侧差动 (mm)'); xlabel('记录时间 (s)')
grid on; xlim([194 239])
sgtitle('37 mm 左侧手压实测 · 交付版')
exportgraphics(fig,fullfile(output,'level_hand.png'),'Resolution',135)
close(fig)
end
