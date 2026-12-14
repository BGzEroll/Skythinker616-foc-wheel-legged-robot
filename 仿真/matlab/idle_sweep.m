function idle_sweep
% 同一平衡会话分两轮对比。Q 每 20 ms，N 为完整 500 拍统计。
root=fileparts(mfilename('fullpath'));
out=fullfile(root,'结果','回稳');
lines=readlines(fullfile(root,'输入','回稳','静止','capture.log'));
rows=@(name) str2double(split(strip(extractAfter(lines(startsWith(lines,name+" ")),name+" "))));
q=rows("Q"); n=rows("N"); f=rows("FILTER");
f=f(1:10,:);
R=windows(q,n,f,14);
names={'tick','ms','ref_rms','step_rms','rate_rms','speed_rms','pos_std','pos_span','pitch_std'};
writetable(array2table(R,'VariableNames',names),fullfile(out,'idle.csv'))
fig=figure('Visible','off','Position',[40 40 1090 760],'Color','w');
set(fig,'DefaultAxesFontName','Microsoft YaHei','DefaultTextFontName','Microsoft YaHei','DefaultAxesFontSize',11);
t=tiledlayout(fig,3,1,'TileSpacing','compact','Padding','compact');
title(t,'无指令静止  |  同一平衡会话两轮交叉复测','FontSize',16)
colors=[.84 .34 .13;0 .49 .46];
for j=1:2
    nexttile;hold on
    for i=[1 5]
        k=f(i,1);
        a=q(q(:,1)>=k+1000 & q(:,1)<k+8000,:);
        x=32.5*(mean(a(:,2:3),2)*2*pi/4096+deg2rad(a(:,4)/100));
        if j==1,y=a(:,6)/100;else,y=x-mean(x);end
        plot((a(:,1)-k-1000)/500,y,'Color',colors(1+(i==5),:))
    end
    if j==1
        ylabel('轮速指令 (rad/s)');legend('原控制','8 ms','Orientation','horizontal','Location','northeast')
    else
        ylabel('相对窗口均值 (mm)');xlabel('时间 (s)')
    end
    grid on;xlim([0 14])
end
nexttile; hold on
for i=1:2
    y=arrayfun(@(m) sqrt(mean(R(R(:,2)==m,2+i).^2)),0:2:8);
    plot(0:2:8,y,'-o','Color',colors(i,:),'LineWidth',1.8)
end
ylabel('均方根 (rad/s)');xlabel('平滑时间常数 (ms)');legend('轮速指令','相邻 2 ms 指令差','Box','off');grid on
exportgraphics(fig,fullfile(out,'idle.png'),'Resolution',130);
close(fig)

lines=readlines(fullfile(root,'输入','回稳','静止','低位积分.log'));
rows=@(name) str2double(split(strip(extractAfter(lines(startsWith(lines,name+" ")),name+" "))));
q=rows("Q"); n=rows("N"); gains=rows("INTEGRAL"); tau=rows("FILTER");
stroke=rows("STROKE"); done=rows("RETURNED"); v=rows("V");
f=gains(gains(:,1)<stroke(1,2),:);
I=windows(q,n,f,30);
names{2}='integral_pct';
tableI=array2table(I,'VariableNames',names);
tableI.ms=8*ones(size(f,1),1);
for j=1:size(tau,1)
    tableI.ms(f(:,1)>=tau(j,1))=tau(j,2);
end
writetable(tableI,fullfile(out,'idle_integral.csv'))
% 每个 75 mm 往返后留 5 s 过渡，随后检查 60 s。侧相机为独立时钟。
assert(isequal(stroke(:,2)+stroke(:,4),done));
H=zeros(size(stroke,1),6);
for i=1:size(stroke,1)
    start=stroke(i,2); ramp=stroke(i,3);
    z=v(v(:,1)>=start & v(:,1)<done(i),:);
    plate=z(:,1)>=start+ramp+250 & z(:,1)<done(i)-ramp-250;
    legs=z(:,3:4)/1000;
    H(i,:)=[stroke(i,1) mean(legs(plate,:),1) max(abs(diff(legs,1,2))) mean(legs(end-4:end,:),1)];
end
writetable(array2table(H,'VariableNames',{'mm','left','right','max_diff','end_left','end_right'}),fullfile(out,'idle_strokes.csv'))
full=done(stroke(:,1)==75);
start=full(1)+2500;
post=windows(q,n,[full+1500 zeros(size(full))],60);
post(:,1)=full;
for i=1:numel(full)
    post(i,2)=gains(find(gains(:,1)<full(i),1,"last"),2);
end
writetable(array2table(post,'VariableNames',names),fullfile(out,'idle_post.csv'))
a=q(q(:,1)>=start & q(:,1)<start+30000,:);
assert(size(a,1)==3000);
time=(a(:,1)-start)/500;
x=32.5*(mean(a(:,2:3),2)*2*pi/4096+deg2rad(a(:,4)/100));
cam=readmatrix(fullfile(root,'输入','回稳','静止','侧视轮心.csv'));
cam=cam(cam(:,1)>=110 & cam(:,1)<170,:);
assert(cam(1,1)<111 && cam(end,1)>169);
fprintf('encoder std %.3f mm, span %.3f mm, last5-first5 %.3f mm\n',std(x,1),range(x),mean(x(end-249:end))-mean(x(1:250)));
fprintf('camera std %.3f px, span %.3f px, last5-first5 %.3f px\n',std(cam(:,2),1),range(cam(:,2)),mean(cam(cam(:,1)>=165,2))-mean(cam(cam(:,1)<115,2)));
fig=figure('Visible','off','Position',[40 40 1080 740],'Color','w');
set(fig,'DefaultAxesFontName','Microsoft YaHei','DefaultTextFontName','Microsoft YaHei','DefaultAxesFontSize',11);
t=tiledlayout(fig,3,1,'TileSpacing','compact','Padding','compact');
title(t,'十档往返后  |  低位无指令连续平衡 60 秒','FontSize',16)
nexttile;plot(time,x-mean(x),'Color',colors(2,:));ylabel('轮轴位置 (mm)');xlim([0 60]);grid on
nexttile;plot(cam(:,1)-110,cam(:,2)-mean(cam(:,2)),'Color',[.18 .38 .7]);ylabel('侧视轮心 (像素)');xlim([0 60]);grid on
nexttile;plot(time,a(:,4)/100,'Color',colors(1,:));ylabel('俯仰 (°)');xlabel('时间 (s)');xlim([0 60]);grid on
exportgraphics(fig,fullfile(out,'idle_return.png'),'Resolution',130);
close(fig)

end

function R=windows(q,n,f,seconds)
R=zeros(size(f,1),9);
for i=1:size(f,1)
    k=f(i,1)+1000;
    finish=k+500*seconds;
    a=q(q(:,1)>=k & q(:,1)<finish,:);
    b=n(n(:,1)-499>=k & n(:,1)<finish,:);
    assert(size(a,1)==50*seconds && size(b,1)>=seconds-1);
    x=32.5*(mean(a(:,2:3),2)*2*pi/4096+deg2rad(a(:,4)/100));
    R(i,:)=[f(i,:) sqrt(mean(b(:,2:5).^2))./[1000 1000 1000 2000] std(x,1) range(x) std(a(:,4)/100,1)];
end
end
