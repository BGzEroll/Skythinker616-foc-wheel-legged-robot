function [cruise,sweep,observer]=wheel_bench
% 对照实测均速、波动、扫频跟踪与同一段 DMA 原始角度的不同测速方法。
root=fileparts(mfilename('fullpath'));
out=fullfile(root,'结果','VMC');
if ~isfolder(out),mkdir(out);end
read=@(name) readmatrix(fullfile(root,'输入','轮速',name+".csv"));
cruise=table; sweep=table; observer=table;
windows=[469 869;1000 1200;2219 2619;2750 2950];
fig=figure('Visible','off','Color','w','Position',[0 0 1220 790]);
set(fig,'DefaultAxesFontName','微软雅黑','DefaultTextFontName','微软雅黑')
tl=tiledlayout(fig,3,2,'Padding','compact','TileSpacing','compact');
title(tl,'轮板架空复测  ·  500 Hz 指令，1 kHz 速度环，20 kHz 调制','FontSize',17)
names=["左轮","右轮"]; sides=["L","R"];
for i=1:2
    side=sides(i);
    for version=["tune","pll","pllSteady"]
        d=read(version+side);
        assert(size(d,1)==3500 && all(abs(diff(d(:,1))-2000)<50))
        angle=unwrap(d(:,3)*2*pi/4096);
        for j=1:4
            idx=windows(j,1)+76:windows(j,2);
            meanSpeed=(angle(idx(end))-angle(idx(1)))*1e6/(d(idx(end),1)-d(idx(1),1));
            row=table(side,version,d(idx(1),2)/100,meanSpeed,std(d(idx,4)/100,1),...
                mean(d(idx,6)),std(d(idx,6),1),'VariableNames',...
                {'side','version','ref','mean_rad_s','speedStd','meanPWM','pwmStd'});
            cruise=[cruise;row];
        end
        if version=="pllSteady",continue,end
        nexttile(tl,2+i);hold on
        plot(d(:,1)*1e-6,d(:,6),'LineWidth',1)
    end
    xlim([2.15 2.4]);grid on;ylabel('调制计数');xlabel('时间 (s)')
    title(names(i)+"  ·  +10 rad/s 平台输出");legend('旧版','新版','Orientation','horizontal')
    for version=["","fast","fth"]
        d=read(version+side);
        assert(size(d,1)==3500 && all(abs(diff(d(:,1))-2000)<50))
        idx=1501:3500;
        err=(d(idx,4)-d(idx,2))/100;
        sweep=[sweep;table(side,version+"step",sqrt(mean(err.^2)),max(abs(d(:,4)))/100,...
            'VariableNames',{'side','series','trackingRMSE','peakSpeed'})];
        nexttile(tl,i);hold on
        if version=="",plot(d(:,1)*1e-6,d(:,2)/100,'k--');end
        if version~="fth"
            if version=="", col=[0 .38 .72];else,col=[.9 .29 0];end
            plot(d(:,1)*1e-6,d(:,4)/100,'Color',col,'LineWidth',1)
        end
    end
    grid on;xlim([.15 .85]);ylim([-1 5.8]);ylabel('角速度 (rad/s)');xlabel('时间 (s)')
    title(names(i)+"  ·  阶跃");legend('指令','旧版','新版','Orientation','horizontal')
    z=read("dmapllSteady"+side);
    t=cumsum(z(:,1))/64e6; t=t-t(1);
    q=unwrap(z(:,2)*2*pi/4096);
    pll=z(:,3)*(2000*pi/4096/2048);
    % 在同一段角度上重放旧一阶差分、5 ms 窗口差分和线性回归。
    ts=(0:.001:t(end))'; x=interp1(t,q,ts,'previous');
    old=filter(1/6,[1 -5/6],[0;diff(x)]/.001);
    window=nan(size(t)); slope=window;
    for k=find(t>=.005)'
        a=find(t<=t(k)-.005,1,'last');
        window(k)=(q(k)-q(a))/(t(k)-t(a));
        span=t(a:k)-mean(t(a:k));
        slope(k)=span'*q(a:k)/(span'*span);
    end
    idx=t>.025;
    data=[pll(idx) interp1(ts,old,t(idx),'previous','extrap') window(idx) slope(idx)];
    observer=[observer;table(side,(numel(t)-1)/t(end),mean(diff(q)==0),...
        std(data(:,1),1),std(data(:,2),1),std(data(:,3),1),std(data(:,4),1),...
        'VariableNames',{'side','DMA_Hz','repeatRatio','pllStd','oldStd','windowStd','regressionStd'})];
    nexttile(tl,4+i);plot(1000*t,window,1000*t,slope,1000*t,pll,'LineWidth',1)
    xlim([10 58]);grid on;ylabel('角速度 (rad/s)');xlabel('时间 (ms)')
    title(names(i)+"  ·  7.38 rad/s 平台起始段，逐次 DMA 回放")
    legend('5 ms 差分','5 ms 拟合','板上 PLL','Orientation','horizontal')
end
writetable(cruise,fullfile(out,'cruise.csv'))
writetable(sweep,fullfile(out,'sweep.csv'))
writetable(observer,fullfile(out,'observer.csv'))
exportgraphics(fig,fullfile(out,'bench.png'),'Resolution',130)
close(fig)
end
