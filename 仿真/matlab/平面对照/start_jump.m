function T=start_jump
% 完整障碍往返，返回起点后跳跃，自动循环回放。
T=run_robot('wheel_jump',.001,'jump');
replay_robot(T,true);
end
