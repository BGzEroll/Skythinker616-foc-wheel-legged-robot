function T=start_course
% 打开带坡台接触的物理模型，播放一次求解得到的往返轨迹。
T=run_robot('wheel_course',.001,'course');
draw_course(T)
replay_robot(T,true);
end
