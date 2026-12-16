function servo_six
% 复算六板 0x47 联调。低速每段 110 拍，取末 70 拍拟合角度斜率。
src=fullfile('输入','速度伺服','六板'); out=fullfile('结果','速度伺服');
fig=figure('Visible','off','Color','w','Position',[0 0 1120 730]);
set(fig,'DefaultAxesFontName','微软雅黑','DefaultTextFontName','微软雅黑')
tl=tiledlayout(fig,3,1,'Padding','compact','TileSpacing','compact');
title(tl,'六板 v1.6.1  ·  双轮架空换向与实车低位起停')
T=table;
for trial=1:3
    lines=readlines(fullfile(src,"low"+trial+".log"));
    d=records(lines,'D');
    assert(size(d,1)==1430 && any(startsWith(lines,'STOP 1430 1 ')))
    t=d(:,1)*1e-6;
    win=(41:110)'+110*(0:12);
    x=t(win); x=x-mean(x);
    ref=d(win(1,:),2).'/100;
    for wheel=1:2
        col=3*wheel;
        a=unwrap(d(:,col)*pi/2048);
        pwm=d(:,col+2);
        rate=sum(x.*(a(win)-mean(a(win))))./sum(x.^2);
        moving=ref~=0;
        T=[T;table(trial,3*wheel,mean(abs(rate-ref)),mean(abs(rate(moving)-ref(moving))),...
            mean(std(pwm(win),1,1)),max(abs(pwm)),...
            'VariableNames',{'trial','slot','mae','movingMAE','pwmStd','pwmPeak'})];
        if trial==1
            if wheel==1
                nexttile(tl); stairs(t,d(:,2)/100,'k--'); hold on
            end
            colors=[.8 .25 .08;.04 .34 .69];
            symbols=['o','+'];
            plot(mean(t(win)),rate,symbols(wheel),'LineWidth',1.5,'Color',colors(wheel,:))
        end
    end
end
disp(T);writetable(T,fullfile(out,'low_speed.csv'))
grid on; xlim([0 2.86]);ylabel('速度 (rad/s)');ylim([-.65 .65])
legend('目标','左轮','右轮','Location','northwest','Orientation','horizontal')
title('架空  ·  每个平台末段的角度拟合速度');xlabel('时间 (s)')

lines=readlines(fullfile(src,'ground.log'));
assert(any(lines=="OFF 0 15 0 48") && any(startsWith(lines,"STOP 4796 1 1")))
q=records(lines,'Q'); f=records(lines,'F'); t=records(lines,'T');
nexttile(tl); hold on
plot(f(:,1)/500,f(:,2)/100,'.','MarkerSize',6)
plot(q(:,1)/500,q(:,4)/100,'LineWidth',1.1)
ylabel('俯仰角 (°)');title('实车  ·  对角起立、低位双轮平衡与折腿停车')
legend('折展关节阶段','双轮纠偏阶段','Location','north','Orientation','horizontal')
markers()
nexttile(tl); hold on
plot(t(:,1)/500,t(:,6)/100,'k--','LineWidth',1.2)
plot(t(:,1)/500,t(:,4)/100,'LineWidth',1.1,'Color',colors(1,:))
plot(t(:,1)/500,t(:,5)/100,'LineWidth',1.1,'Color',colors(2,:))
legend('共模目标','左轮','右轮','Location','north','Orientation','horizontal')
ylabel('速度 (rad/s)');xlabel('时间 (s)');markers()
exportgraphics(fig,fullfile(out,'six.png'),'Resolution',130);close(fig)
end

function a=records(lines,tag)
a=str2double(split(extractAfter(lines(startsWith(lines,tag+" ")),2)));
end

function markers
grid on;xlim([0 9.592]); lim=ylim;ylim(lim+[-.16 .17]*diff(lim))
xline([1.184 3.080 6.512],':',{'纠偏','双轮支撑','停车'},...
    'LabelVerticalAlignment','bottom','LabelOrientation','horizontal','HandleVisibility','off');
end
