function m=wheel_config(motor)
% v1.2.0 基准限幅，v1.3.0 由 fit_fast("bus") 设置。duty 是有符号 PWM 计数，速度为 rad/s。
m=motor;
m.h=.001; m.sample=.002; m.delay=.001;
m.kp=32; m.ki=500; m.alpha=1/6;
m.maxDelta=Inf; m.maxI=55; m.maxU=67; m.maxRef=10;
m.electrical=.0009/2.8;
m.quantum=2*pi/4096;
m.pitch=1; m.scale=1; m.pace=1;
m.skew=0;
end
