function [S,T]=vmc_study
% 保持 500 Hz CAN、1 kHz 轮速 PI。超过 67/10 的算例仅为外推。
[m,trace]=fit_fast;
out=fullfile(fileparts(mfilename('fullpath')),'结果','VMC');
if ~isfolder(out),mkdir(out);end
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
        if i==5,S=U;end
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
    [S,~]=spatial_report(S,'vmc',out);
    check_spatial(S)
    wheel_plot(trace,S,out)
end
end
