function T=wheel_margin
% 架空小信号，忽略库仑摩擦、量化和限幅，PI 当拍带入新积分。
% 连续状态为 [轮速、等效电压、估计速度、角度残差]，电压按 1 ms 零阶保持。
p=spatial_params;
m=fit_fast("bus"); n=fine_params(m);
T=table; names=["L" "R"];
for i=1:2
    for group=["base","slew"]
        if group=="base"
            kp=m.kp; ki=m.ki; w=m.pll;
        else
            kp=n.kp(i); ki=n.ki(i); w=n.pll;
        end
        for ratio=[.85 1 1.15]
            g=m.gain(i)*ratio/p.J(2,2,6);
            a=1/m.electrical;
            A=[-g*m.drag(i) g 0 0;0 -a 0 0;0 0 0 w*w;1 0 -1 -2*w];
            B=[0;a;0;0]; C=[0 0 1 0];
            H=expm([A B;zeros(1,5)]*m.h);
            F=H(1:4,1:4); G=H(1:4,5);
            closed=[F-G*(kp+ki*m.h)*C G;-ki*m.h*C 1];
            rho=max(abs(eig(closed)));
            plant=ss(F,G,C,0,m.h);
            piLoop=tf([kp+ki*m.h -kp],[1 -1],m.h);
            [~,pm,~,wc]=margin(plant*piLoop);
            assert(rho<1 && isfinite(pm) && pm>0)
            T=[T;table(names(i),group,ratio,rho,wc/(2*pi),pm,deg2rad(pm)/wc*1e3,...
                'VariableNames',{'wheel','run','gainScale','rho','crossover_Hz','phaseMargin_deg','delayMargin_ms'})];
        end
    end
end
out=fullfile(fileparts(mfilename('fullpath')),'结果','精调');
if ~isfolder(out),mkdir(out);end
writetable(T,fullfile(out,'margins.csv'))
end
