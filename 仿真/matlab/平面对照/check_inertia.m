function groups=check_inertia
% 逐一读取三个 Simscape 工程的 Solid 参数，与 FreeCAD 导入结果核对。
p=real_params;
expected=[p.m p.com p.J p.products];
for model=["wheel_legged","wheel_course","wheel_jump"]
    mdl=char(model);
    loaded=bdIsLoaded(mdl);
    load_system(mdl)
    actual=zeros(6,10);
    for j=1:6
        h=Simulink.ID.getHandle(sprintf('%s:%d',mdl,p.sid(j)));
        read=@(key) sscanf(erase(get_param(h,key),["[","]"]),'%f')';
        assert(strcmp(get_param(h,'InertiaType'),'Custom'))
        actual(j,:)=[read('Mass') read('CenterOfMass') read('MomentsOfInertia') read('ProductsOfInertia')];
    end
    if ~loaded,close_system(mdl,0);end
    err=max(abs(actual-expected),[],'all');
    fprintf('%s  6 组质量合计 %.6f g，参数最大绝对差 %.3g\n',mdl,sum(actual(:,1))*1000,err);
    assert(err<1e-12)
end
groups=array2table(actual,'VariableNames',{'Mass_kg','Cx_m','Cy_m','Cz_m','Ixx_kgm2','Iyy_kgm2','Izz_kgm2','Iyz_kgm2','Izx_kgm2','Ixy_kgm2'});
groups=addvars(groups,["车身";"前大腿";"后大腿";"前小腿";"后小腿";"车轮"],p.sid','Before',1,'NewVariableNames',{'Group','SID'});
writetable(groups,fullfile(fileparts(fileparts(mfilename('fullpath'))),'结果','平面','rigid_bodies.csv'),'Encoding','UTF-8')
end
