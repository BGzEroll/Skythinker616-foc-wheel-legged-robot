function export_wheel_lqr(out)
% 导出 ESP32 的 500 Hz 反馈矩阵及主机对照向量，状态顺序见 vmc_augmented。
if nargin==0,out=fullfile(fileparts(mfilename('fullpath')),'结果','12V');end
if ~isfolder(out),mkdir(out);end
p=spatial_params; p.wheel=fit_fast("bus");
L=[.084 p.L .123];
for i=1:3,g(i)=spatial_gain(p,L(i));end
assert(all([g.rho]<1))
fid=fopen(fullfile(out,'wheel_gains.h'),'wt');
fprintf(fid,'/* MATLAB export_wheel_lqr, 500 Hz / 1000 Hz, SI */\n');
fprintf(fid,'static const float thigh=%.9ef, shin=%.9ef, half_span=%.9ef;\n',p.a,p.b,p.h);
fprintf(fid,'static const float height[3]={%.9ef,%.9ef,%.9ef};\n',L);
fprintf(fid,'static const float equilibrium[3][6]={\n');
for i=1:3
    fprintf(fid,'    {'); fprintf(fid,'%.9ef,',g(i).tau); fprintf(fid,'},\n');
end
fprintf(fid,'};\nstatic const float gain[3][6][35]={\n');
for i=1:3
    fprintf(fid,'  {\n');
    for j=1:6
        fprintf(fid,'    {');
        fprintf(fid,'%.9ef,',g(i).K(j,:));
        fprintf(fid,'},\n');
    end
    fprintf(fid,'  },\n');
end
fprintf(fid,'};\n');fclose(fid);
test=zeros(101,47);
for i=1:101
    h=.08+i*.0005; j=1+(h>L(2));
    u=min(1,max(0,(h-L(j))/(L(j+1)-L(j))));
    x=sin(i*(1:35)')*.01; s=2*cos(i);
    base=(1-u)*g(j).tau+u*g(j+1).tau;
    base([3 6])=s;
    cmd=base-((1-u)*g(j).K+u*g(j+1).K)*x;
    q=g(2).q;
    q([7 8 10 11])=[.008*sin(i);h;-.008*cos(i);h];
    [~,~,B]=spatial_dynamics(q,zeros(12,1),p);
    test(i,:)=[h s x' q([7 8 10 11])' (vmc_map(q,B)*cmd)'];
end
writematrix(test,fullfile(out,'lqr_vectors.csv'))
end
