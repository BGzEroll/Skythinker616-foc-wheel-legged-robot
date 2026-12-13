function T=tune_report
% 同一指令分别用板载 PLL 和 8 ms 居中角度差分评估，保留真实相位。
root=fileparts(mfilename('fullpath'));
out=fullfile(root,'结果','精调');
if ~isfolder(out),mkdir(out);end
T=table; names=["左轮","右轮"]; sides=["L","R"];
runs=["base","trial","boost","slew","repeat"];
labels=["原版","A","B","C","C 复测"];
fig=figure('Visible','off','Color','w','Position',[0 0 1220 850]);
set(fig,'DefaultAxesFontName','微软雅黑','DefaultTextFontName','微软雅黑')
tl=tiledlayout(fig,3,2,'Padding','compact','TileSpacing','compact');
title(tl,'轮速环架空对照  ·  500 Hz 指令，1 kHz PI，20 kHz FOC','FontSize',17)
for i=1:2
    side=sides(i);
    for j=1:numel(runs)
        run=runs(j);
        d=readmatrix(fullfile(root,'输入','轮速',run+side+".csv"));
        assert(size(d,1)==3500 && all(d(2:end,7)==129) && all(abs(diff(d(2:end,1))-2000)<50))
        t=d(:,1)*1e-6; r=d(:,2)*.01; v=d(:,4)*.01; pwm=d(:,6);
        if j==1,ref=r;end
        assert(isequal(ref,r))
        a=unwrap(d(:,3)*2*pi/4096);
        raw=(a(5:end)-a(1:end-4))./(t(5:end)-t(1:end-4));
        raw=[NaN;NaN;raw;NaN;NaN];
        step=1:1500; sweep=1501:3498;
        % 12 段各 250 ms，分别取末 100 ms。低速取正负 0.5 rad/s。
        window=(76:125)'+(0:11)*125;
        meanRate=(a(window(end,:))-a(window(1,:)))./(t(window(end,:))-t(window(1,:)));
        low=mean(abs(meanRate(8:9)-r(window(1,8:9))));
        jitter=mean(std(pwm(window),1,1));
        mae=mean(abs(v(step)-r(step)));
        pllRMSE=sqrt(mean((v(sweep)-r(sweep)).^2));
        rawRMSE=sqrt(mean((raw(sweep)-r(sweep)).^2));
        % 扫频相同参考的最小二乘正弦投影，报告 10~15 Hz 段的幅比及相位。
        x=t(sweep)-t(1501); ph=2*pi*(x+2.375*x.^2); take=1+4.75*x>=10 & 1+4.75*x<15;
        D=[sin(ph(take)) cos(ph(take)) ones(nnz(take),1)];
        b=D\[r(sweep(take)),v(sweep(take)),raw(sweep(take))];
        H=complex(b(1,:),b(2,:)); H=H/H(1);
        T=[T;table(side,run,mae,low,jitter,pllRMSE,rawRMSE,abs(H(2)),rad2deg(angle(H(2))),...
            abs(H(3)),rad2deg(angle(H(3))),max(abs(pwm)),max(d(:,8)),...
            'VariableNames',{'side','run','stepMAE','lowMeanAbsErr','pwmStd','pllRMSE','rawRMSE',...
            'pllGain','pllPhase_deg','rawGain','rawPhase_deg','peakPWM','reply_us'})];
        nexttile(tl,i);hold on
        if j==1,plot(t,r,'k--');end
        plot(t,v,'LineWidth',1);grid on;xlim([2.39 2.92]);ylabel('速度 (rad/s)')
        title(names(i)+"  ·  反转阶跃");xlabel('时间 (s)')
        nexttile(tl,i+2);hold on
        if j==1,plot(t,r,'k--');end
        plot(t,v,'LineWidth',1);grid on;xlim([6.68 6.92]);ylabel('速度 (rad/s)')
        title(names(i)+"  ·  高频扫频局部");xlabel('时间 (s)')
        nexttile(tl,i+4);hold on
        if j==1,set(gca,"ColorOrderIndex",2);end
        err=reshape(v(1501:3500)-r(1501:3500),200,10);
        plot(1+4.75*(.2:.4:4),sqrt(mean(err.^2)),'-o','LineWidth',1.3)
        grid on;ylabel('反馈跟踪 RMSE (rad/s)');xlabel('频率 (Hz)')
    end
    nexttile(tl,i);legend(["目标" labels],'Orientation','horizontal','Location','southoutside')
end
writetable(T,fullfile(out,'response.csv'))
exportgraphics(fig,fullfile(out,'response.png'),'Resolution',130)
close(fig)
end
