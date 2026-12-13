function [S,metrics]=start_spatial
% 在本目录执行 start_spatial，求解整条路线并开始循环回放。
close(findobj(groot,'Tag','SkyReplay'))
[S,metrics]=spatial_report(run_spatial,'spatial');
replay_spatial(S,true);
end
