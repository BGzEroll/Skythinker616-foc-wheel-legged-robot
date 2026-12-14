function vmc_live(folder,out)
% 只用当前平衡会话的固件拍号分段。V 为 50 Hz，长度 μm，电压 mV。
root=fileparts(mfilename('fullpath'));
if nargin<1,folder=fullfile(root,'输入','VMC实机','行程34');end
if nargin<2,out=fullfile(root,'结果','回稳');end
lines=readlines(fullfile(folder,'capture.log'));
rows=@(name) str2double(split(strip(extractAfter(lines(startsWith(lines,name+" ")),name+" "))));
v=rows("V"); s=rows("STROKE"); g=rows("GAINS"); ends=rows("RETURNED");
assert(all(s(:,2)+s(:,4)==ends(:)))
data=zeros(size(s,1),12);
for i=1:size(s,1)
    k=s(i,2); r=s(i,3); h=s(i,4);
    z=v(v(:,1)>=k & v(:,1)<k+h,:);
    assert(isequal(z(:,1),(k:10:k+h-1)'))
    l=z(:,3:4)/1000;
    e=l-z(:,2)/1000;
    flat=z(:,1)>=k+r+250 & z(:,1)<k+h-r-250;
    data(i,:)=[mean(l(flat,:)),mean(l(z(:,1)>=k+h-100,:)),sqrt(mean(e.^2)),...
        max(abs(e),[],1),max(abs(l(:,1)-l(:,2))),max(abs(z(:,5:8)),[],'all')/1000,...
        min(z(:,9))/100,max(z(:,9))/100];
end
names=["target_mm","tick","ramp_ticks","total_ticks","hold_ticks","amp","kp","kd","swing",...
    "damping","support","ki","left_mm","right_mm","end_L","end_R","rms_L","rms_R",...
    "peak_L","peak_R","diff_mm","peak_V","pitch_min","pitch_max"];
writetable(array2table([s g round(data,5)],'VariableNames',names),fullfile(out,'vmc_live.csv'))
navy=[.08 .19 .32]; teal=[0 .50 .46]; orange=[.85 .32 .08];
f=figure('Visible','off','Position',[60 60 1130 820],'Color','w');
set(f,'DefaultAxesFontName','Microsoft YaHei','DefaultTextFontName','Microsoft YaHei',...
    'DefaultAxesFontSize',11,'DefaultAxesXColor',navy,'DefaultAxesYColor',navy);
layout=tiledlayout(f,4,1,'TileSpacing','compact','Padding','compact');
title(layout,'双轮持续平衡  |  四关节 VMC 带载往返','FontSize',17,'Color',navy)
for n=1:4
    if n==1,a=s(end-12,2);b=ends(end-3);else,a=s(end-2,2);b=ends(end);end
    w=v(v(:,1)>=a & v(:,1)<b,:); t=(w(:,1)-a)/500;
    nexttile; hold on
    if n<3
        plot(t,w(:,3)/1000,'Color',teal,'LineWidth',2.4)
        plot(t,w(:,4)/1000,'Color',orange,'LineWidth',1.3)
        plot(t,w(:,2)/1000,'--','Color',navy)
        ylabel('伸长 (mm)');ylim([-4 82])
        if n==1
            title('十档连续往返，目标 2 至 75 mm');legend('左腿','右腿','指令','Orientation','horizontal','Location','northwest','Box','off')
        else
            title('75 mm 连续三次，以下三图共用同一时间轴')
        end
    elseif n==3
        plot(t,(w(:,3)-w(:,2))/1000,'Color',teal)
        plot(t,(w(:,4)-w(:,2))/1000,'Color',orange)
        ylabel('误差 (mm)');ylim([-1 1])
    else
        plot(t,w(:,9)/100,'Color',navy,'LineWidth',1.3)
        ylabel('俯仰 (°)');xlabel('时间 (s)')
    end
    xlim([0 (b-a)/500]); grid on
    if n==1,xlabel('时间 (s)');end
end
exportgraphics(f,fullfile(out,'vmc_live.png'),'Resolution',130)
close(f)
end
