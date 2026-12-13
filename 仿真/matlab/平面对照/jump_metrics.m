function M=jump_metrics(T,rawN)
% 用未重采样的水平地面法向力确定主腾空段的起止，排除触地后的小反跳。
[gap,idx]=max(T.gap);
touch=rawN.Data>1e-4;
a=find(touch & rawN.Time<T.t(idx),1,'last');
z=find(touch & rawN.Time>T.t(idx),1);
landing=rawN.Time>11.3 & rawN.Time<11.6;
M=table(1000*gap,T.t(idx),rawN.Time(a),rawN.Time(z),1000*(rawN.Time(z)-rawN.Time(a)),...
    max(rawN.Data(landing)),min(T.length)*1000,max(T.length)*1000,1000*T.travel(end),...
    'VariableNames',{'peak_mm','peak_s','lift_s','touch_s','air_ms','peakContact_N','minLeg_mm','maxLeg_mm','endX_mm'});
disp(M)
end
