function R=settle_lqi
% 固定腿水平面小信号，轮速指令延迟一拍。第六个状态积分轮轴对地位置误差/r。
a=58; b=.325; dt=.002;
weights=[.08 .005 100 1 .08 .5; .08 .005 100 1 .08 2; .32 .005 100 1 .08 8;
         .32 .005 100 1 .16 8; .32 .005 100 1 .32 8; .72 .005 100 1 .5 12;
         .72 .005 100 1 .8 20; .72 .005 100 1 1.2 32; 1 .005 100 1 .32 32; .1 .001 80 .1 .2 3; .2 .001 40 .1 .2 6; .08 .001 20 .05 .2 2; .06 .001 15 .03 .2 1; .12 .001 10 .03 .2 3];
% 将标称响应时间也纳入搜索。每个候选在相同扰动网格上验证。
R=[];
candidates=[b*ones(size(weights,1),1) .012*ones(size(weights,1),1) weights zeros(size(weights,1),1)];
for b0=[.305 .325 .345]
    for k=[-.5 -.25 .25 .5 .75]
        for qi=[5 12 32]
            candidates(end+1,:)=[b0 .012 .15 .001 12 .05 .2 qi k]; %#ok<AGROW>
        end
    end
end
% 低速振荡集中在 1.5~2 Hz，搜索轮速反馈较小的方案。
for b0=[.325 .35 .375]
    for k=[0 .25 .5]
        for qi=[1.5 3 5]
            for qv=[.1 .5]
                candidates(end+1,:)=[b0 .012 .25 qv 8 .01 .2 qi k]; %#ok<AGROW>
            end
        end
    end
end
% 在全网格稳定的前提下提高位置积分响应，限制低速正反馈。
for b0=[.26 .28 .30]
    for tau=[.008 .012 .016]
        for k=[.375 .5 .625]
            for qi=[9 16 24]
                candidates(end+1,:)=[b0 tau .08 .001 10 .05 .2 qi k]; %#ok<AGROW>
            end
        end
    end
end
for c=candidates'
    b0=c(1); tau0=c(2); w=c(3:8); k=c(9);
    [A,B]=plant(a,b0,tau0,dt);
    d=[0;k;0;0;0;0];
    [K,~,ev]=dlqr(A,B,diag([w(1:4);0;w(6)])+w(5)*(d*d'),w(5),-w(5)*d);
    rho=0; band=0;
    for tau=[.008 .012 .020 .030 .040]
        for lag=5:10
            for offset=0:1
                for j=[.28 .30 .325 .35]
                    f=settle_multirate(a,j,tau,K,lag,offset);
                    rho=max(rho,f);
                    if tau>=.012 && lag<=9, band=max(band,f); end
                end
            end
        end
    end
    row=[c' K max(abs(ev)) rho band];
    fprintf('Q %.2f R %.2f I %.2f  K',w(1),w(5:6)); fprintf(' %.6f',K);
    fprintf(' rho %.6f worst %.6f band %.6f\n',row(end-2:end))
    R=[R;row]; %#ok<AGROW>
end
writematrix(R,'settle_gains.csv')
end

function [A,B]=plant(a,b,tau,h)
F=[0 1 0 0 0 0;0 -1/tau 0 0 1/tau 0;0 0 0 1 0 0;0 b/tau a 0 -b/tau 0;zeros(1,6);1 0 1 0 0 0];
A=expm(F*h); A(5,:)=0; B=[0;0;0;0;1;0];
end
