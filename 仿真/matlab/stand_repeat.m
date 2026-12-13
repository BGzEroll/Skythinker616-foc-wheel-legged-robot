function stand_repeat(folder)
% 同一试验计划重复两次，比较四关节 AS5600 的保持段位置和散布。
if nargin==0,folder=fullfile(fileparts(mfilename('fullpath')),'输入','支架试锁');end
plans=readtable(fullfile(folder,'plans.csv'),'TextType','string');
assert(all(plans.ticks==1600 & plans.off==1 & plans.reason==0))
names=["liftC","liftC2"];
assert(isequal(plans{plans.file==names(1),2:13},plans{plans.file==names(2),2:13}))
for k=1:2
    d=readtable(fullfile(folder,names(k)+".csv"));
    assert(height(d)==1600 && all(d.valid==15))
    plateau=751:920; % 拍号 750–919
    assert(all(d.enabled(plateau)==15))
    q=d{:,["s1","s2","s4","s5"]};
    a=q(plateau,:); % 此姿态远离编码器回绕点
    m(k,:)=mean(a);
    fprintf('%s mean counts %.3f %.3f %.3f %.3f\n',names(k),m(k,:))
    fprintf('std deg %.3f %.3f %.3f %.3f\n',std(a,1)*360/4096)
end
fprintf('absolute delta deg %.4f %.4f %.4f %.4f\n',abs(diff(m))*360/4096)
end
