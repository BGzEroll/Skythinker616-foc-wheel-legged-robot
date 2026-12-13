function [S,m]=hub_study(left,right)
% 参数管理页的两轮 12 V 分级数据。按同一次配置重新辨识并计算 VMC 和 LQR。
if nargin==0
    root=fullfile(fileparts(mfilename('fullpath')),'输入','主控采集');
    left=fullfile(root,'busLeft'); right=fullfile(root,'busRight');
end
m=fit_fast("fine",[string(left) string(right)]);
S=run_spatial(.0005,14,m);
fprintf('终点 %.6f m，俯仰峰值 %.4f°，横滚峰值 %.4f°\n',...
    S.q(end,1),max(abs(rad2deg(S.q(:,5)))),max(abs(rad2deg(S.q(:,4)))))
end
