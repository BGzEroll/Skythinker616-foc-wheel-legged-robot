function m=hub_params(file,source,m)
% 用整车 JSON 中的实际参数替换原实验基线，保留已辨识的力矩、摩擦模型。
if nargin<2,source="active";end
assert(any(string(source)==["active","saved"]))
d=jsondecode(fileread(file));
assert(d.schema==1 && isequal([d.slots.slot],1:6),'需要 schema 1 整车备份')
w=d.slots([3 6]);
assert(isequal(string({w.uid}),["05D9FF393937574643065522" "05D9FF333830545043235770"]),...
    '当前辨识数据只适用于原左右轮')
assert(all(arrayfun(@(s) isstruct(s.(source)),w)),'轮板未同步，可选 saved')
p=[w.(source)];
assert(all([p.phase_mohm]>0 & [p.phase_uh]>0),'需要相电阻与相电感')
if nargin<3,m=fit_fast("fine");end
m.kp=[p.kp]';
m.ki=round([p.ki]'*m.h*65536)/(65536*m.h);
m.pll=[p.pll]';
m.maxDelta=round([p.delta_milli]'*65536/1000)/65536;
m.maxI=[p.integral_limit]'; m.maxU=[p.pwm_limit]';
m.maxRef=[p.speed_centi]'/100;
m.electrical=.001*[p.phase_uh]'./[p.phase_mohm]';
m.hardware=p;
if any([p.sf]~=3 | [p.fth]~=0 | [p.lead_us]~=200 | [p.poles]~=7 | ...
        [p.direction]~=[-1 1] | [p.electrical_zero]~=[43846 49791])
    warning('滤波、相位或电机标定变化，原辨识模型需要重测')
end
end
