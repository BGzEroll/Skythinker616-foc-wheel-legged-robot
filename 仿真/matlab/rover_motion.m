function rover_motion
% 从 25 mm 六输入反馈展开纵向非零参考。先用 rover_lqi 生成系数表。
p=readtable(fullfile('结果','联合控制','poles.csv'));
m=p(p.mm==25,:); r=.0325;
% 从固件头文件读取中位联合反馈第一行。
header=fileread(fullfile('..','..','code','esp32','main','rover_gains.h'));
body=extractBefore(extractAfter(header,'float coupled[5][6][24]={'),'};');
rows=regexp(body,'\{([^{}]+f,)\}','tokens');
K=sscanf(strrep(rows{13}{1},'f',''),'%f,');
% p'' = a*p - b*theta''，令 z=theta+p/b。z 单位 rad，x_ref=r*z。
% theta=z-z''/a，p=b*z''/a。用低频近似 u≈theta'+tau*theta''。
% 代入共模反馈，扣除上一拍已有的低频部分。忽略四阶导和高阶时延。
ka=((K(1)-m.b*K(3))/m.a+(1-K(7))*m.tau)/r;
kj=(K(2)-m.b*K(4)-1+K(7))/(m.a*r);
fprintf('25 mm 加速度项 %.3f，变化率项 %.3f\n',ka,kj)
% 近似值只用于选前馈初值。考虑腿的柔顺、实测带载偏差和非同步采样，
% 实车采用 -5.7、-0.45，保留原反馈增益。参考斜率和变化率来自 80 ms 双一阶环节。
end
