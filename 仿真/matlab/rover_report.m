function rover_report
% HTTP 快照按 500 Hz 控制拍号定位，姿态在读取快照时取样。
src=fullfile('输入','联合控制');
out=fullfile('结果','联合控制');
if ~isfolder(out),mkdir(out);end
trip=readtable(fullfile(src,'final.csv'));
park=readtable(fullfile(src,'resident.csv'));
for d={trip,park}
    r=d{1}; j=r.mobile==1;
    assert(all(r.overruns==0) && all(r.saturated==0))
    fprintf('总拍数 %d，工作时间峰值 %d us，停车确认 %d\n',r.ticks(end),max(r.peak_tick_us),r.off(end))
    assert(all(r.enabled(j)>=48))
end
k=park.time_s>=12 & park.time_s<14;
fprintf('回正后俯仰、横滚平均绝对值 %.3f %.3f deg\n',mean(abs(park.pitch_deg(k))),mean(abs(park.roll_deg(k))))
k=trip.time_s>=15.5 & trip.time_s<16.5;
fprintf('高位平均里程 %.2f mm，航向 %.3f deg\n',mean(trip.distance_mm(k)),mean(trip.yaw_deg(k)))
f=figure('Visible','off','Position',[0 0 1220 840],'Color','white');
t=tiledlayout(3,2,'Padding','compact','TileSpacing','compact');
title(t,'轮腿联合控制实车快照  /  ESP32 v1.8.0  ·  六板 v1.7.0')
nexttile
plot(trip.time_s,[trip.left_mm trip.right_mm],'LineWidth',1.5)
title('全行程往返  ·  折腿时中止');ylabel('伸长量 (mm)');legend('左腿','右腿','Location','northwest')
nexttile
plot(park.time_s,[park.left_mm park.right_mm],'LineWidth',1.5)
title('常驻版转向复测  ·  已折腿断驱');ylabel('伸长量 (mm)')
nexttile
plot(trip.time_s,[trip.position_ref_mm trip.distance_mm],'LineWidth',1.5)
legend('参考','估计','Location','northwest');ylabel('相对里程 (mm)')
nexttile
plot(park.time_s,[park.pitch_deg park.roll_deg],'LineWidth',1.3)
legend('俯仰','横滚','Location','northwest');ylabel('车身姿态 (°)')
for r={trip,park}
    d=r{1};
    nexttile
    plot(d.time_s,[d.heading_ref_deg d.yaw_deg],'LineWidth',1.5)
    ylabel('相对航向 (°)');xlabel('启动后时间 (s)');legend('参考','估计','Location','southwest')
end
ax=findall(f,'Type','axes');
for i=1:length(ax)
    a=ax(i);grid(a,'on');a.FontSize=11;
    if a.Layout.Tile==4
        xlim(a,[5 16])
    elseif mod(a.Layout.Tile,2)
        xlim(a,[5 24.5])
    else
        xlim(a,[5 16.8])
    end
end
exportgraphics(f,fullfile(out,'实车.png'),'Resolution',134)
close(f)
end
