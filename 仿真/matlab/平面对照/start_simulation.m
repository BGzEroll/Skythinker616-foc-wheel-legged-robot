function T=start_simulation
% 将 MATLAB 当前文件夹设到本工程，执行 start_simulation。
mdl='wheel_legged';
T=run_robot(mdl,.001,'drive');
draw_report(T);
f=replay_robot(T);
b=findobj(f,'Style','togglebutton');
b.Value=1;
feval(b.Callback,b,[]);
end
