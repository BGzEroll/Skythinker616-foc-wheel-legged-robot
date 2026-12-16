function servo_report
% 与 tune_report 相同的实际时间、8 ms 居中角差及 10~15 Hz 投影口径。
out=fullfile('结果','速度伺服');
if ~isfolder(out),mkdir(out);end
src=fullfile('输入','速度伺服');
S=readtable(fullfile(src,'stats.csv'),'TextType','string');
T=table;
fig=figure('Visible','off','Color','w','Position',[0 0 1100 650]);
set(fig,'DefaultAxesFontName','微软雅黑','DefaultTextFontName','微软雅黑')
tl=tiledlayout(fig,2,2,'Padding','compact','TileSpacing','compact');
title(tl,'12 V 架空实测  ·  500 Hz 指令，保持原始时间对齐')
sides=["L","R"]; names=["左轮","右轮"];
for j=1:2
    for group=["base","servo"]
        run=group+sides(j);
        d=readmatrix(fullfile(src,run+".csv"));
        s=S(S.run==run,:);
        assert(height(s)==2 && s.stopped(2) && size(d,1)==3500 && all(d(4:end,7)==129))
        t=d(:,1)*1e-6; r=d(:,2)/100; v=d(:,4)/100; pwm=d(:,6);
        a=unwrap(d(:,3)*pi/2048);
        raw=[NaN;NaN;(a(5:end)-a(1:end-4))./(t(5:end)-t(1:end-4));NaN;NaN];
        ix=(76:125)'+(0:11)*125;
        w=(a(ix(end,:))-a(ix(1,:)))./(t(ix(end,:))-t(ix(1,:)));
        low=mean(abs(w(8:9)-r(ix(1,8:9))));
        step=1:1500; sweep=1501:3498;
        x=t(sweep)-t(1501); ph=2*pi*(x+2.375*x.^2);
        take=1+4.75*x>=10 & 1+4.75*x<15;
        D=[sin(ph(take)) cos(ph(take)) ones(nnz(take),1)];
        b=D\[r(sweep(take)) v(sweep(take)) raw(sweep(take))];
        H=complex(b(1,:),b(2,:)); H=H/H(1);
        T=[T;table(run,mean(abs(v(step)-r(step))),low,mean(std(pwm(ix),1,1)),...
            rms(v(sweep)-r(sweep)),rms(raw(sweep)-r(sweep)),abs(H(2)),rad2deg(angle(H(2))),...
            abs(H(3)),rad2deg(angle(H(3))),max(abs(v(step))),max(abs(pwm)),max(d(:,8)),...
            20000*diff(s.reads)/diff(s.ticks),mod(diff(s.cycles),2^32)/diff(s.ticks),...
            'VariableNames',{'run','stepMAE','lowMeanAbsErr','pwmStd','pllRMSE','rawRMSE',...
            'pllGain','pllPhase_deg','rawGain','rawPhase_deg','peakSpeed','peakPWM','reply_us','read_Hz','avgCycles'})];
        for k=1:2
            nexttile(tl,j+2*(k-1));hold on
            if group=="base"
                stairs(t,r,'k--','LineWidth',1.2)
                color=[.78 .31 .12];
            else
                color=[.02 .4 .65];
            end
            plot(t,v,'LineWidth',1.3,'Color',color);grid on
            if k==1
                xlim([2.45 2.58]); title(names(j)+"  ·  正反转")
            else
                xlim([6.7 6.95]); title(names(j)+"  ·  扫频末段")
                if group=="servo", legend('指令','1 kHz PI','20 kHz PI + 超前','Location','southoutside','Orientation','horizontal');end
            end
            xlabel('时间 (s)'); ylabel('速度 (rad/s)')
        end
    end
end
disp(T); writetable(T,fullfile(out,'response.csv'))
exportgraphics(fig,fullfile(out,'response.png'),'Resolution',130)
close(fig)

% 复用 vmc_height 的低位和高位增益，比较加入指令超前前后的局部稳定性。
G=readmatrix(fullfile('结果','回稳','vmc_height.csv'));
rows=[];
for group=[1 7]
    if group==1, b=.30;else, b=.18;end
    for tau=[.009 .016 .030]
        for lead=[0 .5]
            worst=0;
            for a=[42 65]
                for lag=[6 8 10]
                    for offset=0:1
                        worst=max(worst,settle_multirate(a,b,tau,G(group,2:7),lag,offset,lead));
                    end
                end
            end
            rows(end+1,:)=[group,b,tau,lead,worst]; %#ok<AGROW>
        end
    end
end
R=array2table(rows,'VariableNames',{'gainRow','b','tau','lead','rho'});
disp(R); writetable(R,fullfile(out,'lqi.csv'))

% 历史正反转 24 rad/s 平台对机械角作四阶投影，保留相位。
U=table;
for run=["busL","busR","fineL","fineR"]
    d=readmatrix(fullfile('输入','轮速',run+".csv"));
    for sign=[1 -1]
        idx=(551:750)+(sign<0)*1750;
        t=d(idx,1)*1e-6; a=unwrap(d(idx,3)*pi/2048);
        D=[ones(size(t)) t-mean(t) cos(4*a) sin(4*a)];
        c=D\[a d(idx,4)/100 d(idx,6)];
        h=complex(c(3,:),-c(4,:));
        U=[U;table(run,sign*24,abs(h(1))*4096/(2*pi),rad2deg(angle(h(1))),abs(h(2)),abs(h(3)),...
            'VariableNames',{'run','ref','angle4_counts','phase_deg','rate4','pwm4'})];
    end
end
disp(U);writetable(U,fullfile(out,'order4.csv'))
end
