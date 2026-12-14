function idle_grid
% 保持 settle_lqi 的 240 个低位工况，用实际的一阶平滑和积分倍率更新增益。
out=fullfile(fileparts(mfilename('fullpath')),'结果','回稳');
G=readmatrix(fullfile(out,'settle_gains.csv'));
runs=[(0:2:12)' 100*ones(7,1);8*ones(4,1) [50;75;125;150]];
time=[.008 .012 .020 .030 .040]; b=[.28 .30 .325 .35];
for i=1:size(runs,1)
    alpha=2/(2+runs(i,1));
    K=alpha*G(163,10:15);
    K(5)=K(5)-(1-alpha);
    K(6)=K(6)*runs(i,2)/100;
    rho=zeros(5,6,2,4);
    for j=1:5
        for lag=5:10
            for offset=0:1
                for k=1:4
                    rho(j,lag-4,offset+1,k)=settle_multirate(58,b(k),time(j),K,lag,offset);
                end
            end
        end
    end
    runs(i,3:4)=[max(rho,[],'all') nnz(rho>=1)];
end
writetable(array2table(runs,'VariableNames',{'ms','integral_pct','max_rho','unstable'}),fullfile(out,'idle_grid.csv'))
end
