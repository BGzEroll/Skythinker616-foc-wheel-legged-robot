function R=vmc_search
[m,~]=fit_fast("fine");
cases=[6 6 24 24 1.7;14 6 40 40 2;22 8 46 46 3;32 6 54 54 3;40 6 70 70 4;20 4 45 45 1.2];
R=[];
for i=1:size(cases,1)
    S=vmc_settle(cases(i,:),.0005,m);
    x=(S.left(:,1)+S.right(:,1))/2;
    e=1000*(x-S.xRef);
    after=S.t>=1;
    still=(S.t>=2.5 & S.t<3)|(S.t>=4.5 & S.t<5)|(S.t>=6.5 & S.t<7)|S.t>8.5;
    row=[cases(i,:) max(abs(e(after))) rms(e(after)) max(abs(e(still))) ...
         max(abs(rad2deg(S.q(after,5)))) max(abs(S.target-S.q(:,[8 11])),[],'all')*1000 ...
         max(abs(S.tau(:,[1 2 4 5])),[],'all') min(min(S.left(:,5),S.right(:,5)))];
    R=[R;row]; %#ok<AGROW>
    writematrix(R,'vmc_search.csv')
    movefile('vmc_low.csv',sprintf('vmc_case%d.csv',i))
    disp(row)
end
end
