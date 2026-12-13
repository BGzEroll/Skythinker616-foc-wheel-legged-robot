function [S,T]=vmc_study(dataset)
% 500 Hz CAN、1 kHz 轮速 PI。无参数时复现 v1.2.0 历史研究。
if nargin==0,dataset="fast";end
if dataset=="bus" || dataset=="fine"
    [m,trace]=fit_fast(dataset);
    folder='12V'; tag='bus'; nominal=1;
    if dataset=="fine",folder='精调'; tag='fine';end
    % 基准、半步长、延迟、两种增益偏差、旧速度和调制约束。
    cases=[repmat([m.maxU m.maxRef 1 1 10],5,1),...
        [1 .5 0; 1 .25 0; 2 .5 0; 1 .5 -.15; 1 .5 .15];...
        67 10 1 1 10 1 .5 0
        67 m.maxRef 1 1 10 1 .5 0
        m.maxU 10 1 1 10 1 .5 0
        400 24 1 1 10 1 .5 0];
else
    folder='VMC'; tag='vmc'; nominal=5;
    [m,trace]=fit_fast;
    cases=[... % 调制 轮速 行程倍率 行驶速度倍率 坡高mm 延迟ms 步长ms 左右扰动
        67 10 1    1   10 1 .5  0
        67 10 .45  1   10 1 .5  0
        67 10 1   .45  10 1 .5  0
        67 10 1   .45   0 1 .5  0
        400 24 1   1   10 1 .5  0
        400 24 1   1   10 1 .25 0
        400 24 1   1   10 2 .5  0
        400 24 1   1   10 1 .5 -.15
        320 20 1   1   10 1 .5  0
        100 10 1   1    0 1 .5  0];
end
out=fullfile(fileparts(mfilename('fullpath')),'结果',folder);
if ~isfolder(out),mkdir(out);end
Y=nan(size(cases,1),10);
S=[];
for i=1:size(cases,1)
    r=cases(i,:);
    m.maxU=r(1); m.maxRef=r(2); m.scale=r(3); m.pace=r(4);
    m.bump=r(5)*.001; m.delay=r(6)*.001; m.skew=r(8);
    try
        U=run_spatial(r(7)*.001,14+9.2*(1/m.pace-1),m);
        Y(i,:)=[U.t(end), max(abs(U.q(:,1)-U.xRef))*1000, U.q(end,1)*1000,...
            rad2deg(max(abs(U.q(:,[5 6])))), max(abs(U.wheel(:,1:2)),[],'all'),...
            max(abs(U.wheel(:,9:10)),[],'all'), max(abs(U.wheel(:,3:4)),[],'all'),...
            max(abs(U.tau(:,[3 6])),[],'all'),max(min(U.left(:,4),U.right(:,4)))*1000];
        if i==nominal,S=U;end
    catch ex
        if ~strcmp(ex.identifier,'wheel:fall'),rethrow(ex);end
        Y(i,1)=sscanf(ex.message,'%f',1); disp(ex.message);
    end
    disp([i Y(i,:)])
    T=array2table([cases(1:i,:) Y(1:i,:)],'VariableNames',{'maxPWM','maxRef','scale','pace',...
        'bump_mm','delay_ms','dt_ms','skew','seconds','peakXerr_mm','endX_mm','pitch_deg',...
        'yaw_deg','ref_rad_s','peakPWM','speed_rad_s','torque_Nm','jump_mm'});
    writetable(T,fullfile(out,'cases.csv'))
end
if ~isempty(S)
    [S,~]=spatial_report(S,tag,out);
    check_spatial(S)
    wheel_plot(trace,S,out)
end
end
