function T=bus_bench(dataset)
% 取 2、6、14 rad/s 平台末 100 ms 和 24 rad/s 平台末 250 ms。
root=fileparts(mfilename('fullpath'));
if nargin==0,dataset="bus";end
folder='12V';
if dataset=="fine",folder='精调';end
out=fullfile(root,'结果',folder);
if ~isfolder(out),mkdir(out);end
T=table;
for side=["L" "R"]
    d=readmatrix(fullfile(root,'输入','轮速',dataset+side+".csv"));
    a=unwrap(d(:,3)*2*pi/4096);
    for offset=[0 1750]
        first=offset+[100 200 350 500];
        last=offset+[200 350 500 750];
        for j=1:4
            k=first(j)+1:last(j);
            idx=last(j)-(49+75*(j==4)):last(j);
            rate=(a(idx(end))-a(idx(1)))*1e6/(d(idx(end),1)-d(idx(1),1));
            % 按机械角拟合每转四次的速度分量。低速短窗覆盖不足一圈。
            amp=NaN; residual=NaN;
            if j==4
                window=last(j)-199:last(j);
                theta=a(window)*4;
                z=d(window,4)/100;
                D=[cos(theta) sin(theta) ones(size(theta))];
                b=D\z; amp=norm(b(1:2)); residual=std(z-D*b,1);
            end
            row=table(side,d(k(1),2)/100,rate,mean(d(idx,4))/100,std(d(idx,4)/100,1),...
                mean(d(idx,6)),max(abs(d(k,6))),max(abs(d(k,4)))/100,amp,residual,...
                'VariableNames',{'side','ref','angle_rad_s','pll_rad_s','pllStd','meanPWM','peakPWM','peak_rad_s','order4_rad_s','residualStd'});
            T=[T;row];
        end
    end
end
writetable(T,fullfile(out,'bench.csv'))
end
