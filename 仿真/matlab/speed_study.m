function [S,T]=speed_study
% maxU=67 为架空上限。其余仅用于推算执行器需求，不能回写给实车。
[motor,trace,cruise]=fit_wheels;
out=fullfile(fileparts(mfilename('fullpath')),'结果','轮速');
if ~isfolder(out),mkdir(out);end
writetable(cruise,fullfile(out,'cruise.csv'))
cases=[... % maxU maxRef 轨迹倍率 整车Hz PI_Hz 延迟ms dt_ms 左右增益扰动
    67   4 .3  500 1000 1 .5  0
    67   4 1   500 1000 1 .5  0
    400 24 1   500 1000 1 .5  0
    400 24 1   250 1000 1 .5  0
    400 24 1  1000 1000 1 .5  0
    400 24 1   500 2000 1 .5  0
    400 24 1   500 1000 2 .5  0
    400 24 1   500 1000 1 .25 0
    320 20 1   500 1000 1 .5  0
    400 24 1   500 1000 1 .5 .15
    400 24 1   500 1000 1 .5 -.15
    67  10 1   500 1000 1 .5  0
    67  10 .45 500 1000 1 .5  0];
cases(:,9)=1; % 同程行驶速度倍率
cases(end+1,:)=[67 10 1 500 1000 1 .5 0 .45];
cases(:,10)=55;
cases(1:2,10)=35; % v1.1.0
cases(end+1,:)=[67 10 1 500 1000 1 .5 0 1 35]; % v1.1.1
Y=nan(size(cases,1),10);
for i=1:size(cases,1)
    r=cases(i,:); m=wheel_config(motor);
    m.maxU=r(1); m.maxRef=r(2); m.scale=r(3); m.sample=1/r(4);
    m.h=1/r(5); m.alpha=1-(5/6)^(m.h/.001); m.delay=r(6)*.001;
    m.skew=r(8); m.pace=r(9); m.maxI=r(10);
    try
        U=run_spatial(r(7)*.001,14+9.2*(1/m.pace-1),m);
    catch ex
        if ~strcmp(ex.identifier,'wheel:fall'),rethrow(ex);end
        Y(i,1)=sscanf(ex.message,'%f',1); disp(ex.message); continue
    end
    Y(i,:)=[U.t(end), max(abs(U.q(:,1)-U.xRef))*1000, U.q(end,1)*1000,...
        rad2deg(max(abs(U.q(:,[5 6])))), max(abs(U.wheel(:,1:2)),[],'all'),...
        max(abs(U.wheel(:,9:10)),[],'all'), max(abs(U.wheel(:,3:4)),[],'all'),...
        max(abs(U.tau(:,[3 6])),[],'all'),max(min(U.left(:,4),U.right(:,4)))*1000];
    if i==3
        S=U;
        [S,~]=spatial_report(S,'wheel',out);
        check_spatial(S)
        wheel_plot(trace,S,out)
    end
    disp([i Y(i,:)])
end
T=array2table([cases Y],'VariableNames',{'maxPWM','maxRef','scale','outerHz','innerHz',...
    'delay_ms','dt_ms','skew','pace','maxI','seconds','peakXerr_mm','endX_mm','pitch_deg','yaw_deg',...
    'ref_rad_s','peakPWM','speed_rad_s','torque_Nm','jump_mm'});
writetable(T,fullfile(out,'cases.csv'))
disp(T)
end
