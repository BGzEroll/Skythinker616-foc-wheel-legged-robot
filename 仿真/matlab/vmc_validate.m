function R=vmc_validate
% 比较相同步进轨迹下的半步长、不同腿长、力矩误差、关节迟滞与摩擦。
[m,~]=fit_fast("fine");
cases=[.5 0 0 0 75 1;.25 0 0 0 75 1;.5 0 0 0 72 1;.5 0 0 0 84 1;
       .5 0 0 0 75 2;.5 .05 0 0 75 1;.5 0 .5 0 75 1;.5 0 1 0 75 1;
       .5 0 0 3 75 1;.5 .05 .5 3 75 1;.5 -.05 .5 3 75 1];
R=[];
for i=1:size(cases,1)
    r=cases(i,:); row=nan(1,8);
    try
        S=vmc_settle([40 6 70 70 4],r(1)*.001,m,r(2:end));
        x=(S.left(:,1)+S.right(:,1))/2;
        e=1000*(x-S.xRef);
        after=S.t>=1;
        still=(S.t>=2.5 & S.t<3)|(S.t>=4.5 & S.t<5)|(S.t>=6.5 & S.t<7)|S.t>8.5;
        row=[S.t(end) max(abs(e(after))) rms(e(after)) max(abs(e(still))) ...
             max(abs(rad2deg(S.q(after,5)))) max(abs(S.target-S.q(:,[8 11])),[],'all')*1000 ...
             max(abs(S.tau(:,[1 2 4 5])),[],'all') min(min(S.left(:,5),S.right(:,5)))];
        movefile('vmc_low.csv',sprintf('vmc_check%d.csv',i))
    catch ex
        if ~strcmp(ex.identifier,'wheel:fall') && ~contains(ex.message,'五连杆'),rethrow(ex);end
        fprintf('case %d failed: %s\n',i,ex.message)
    end
    R=[R;r row]; %#ok<AGROW>
    writematrix(R,'vmc_validate.csv')
end
end
