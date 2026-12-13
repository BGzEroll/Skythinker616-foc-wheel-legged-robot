function robot_view(mdl)
% 只收起本工程先前生成的窗口，保留有未保存编辑的模型。
close(findobj(groot,'Tag','SkyReplay'))
close(findobj(groot,'Tag','SkyReport'))
for name={'wheel_legged','wheel_course','wheel_jump'}
    id=name{1};
    if ~strcmp(mdl,id) && bdIsLoaded(id) && strcmp(get_param(id,'Dirty'),'off') ...
            && strcmp(get_param(id,'SimulationStatus'),'stopped') ...
            && strcmpi(get_param(id,'FileName'),fullfile(pwd,[id '.slx']))
        close_system(id,0)
    end
end
open_system(mdl)
end
