function G=fixed_leg_lqr(out)
% 两轮同速、平路纯滚动、五连杆形状固定。状态为相对轮角、轮速、俯仰、俯仰角速度和上一拍轮速命令。
if nargin==0,out=fullfile(fileparts(mfilename('fullpath')),'结果','固定腿');end
if ~isfolder(out),mkdir(out);end
p=spatial_params;
L=[.084 p.L .123 .145]; dt=.002;
for i=1:numel(L)
    [T,q]=constraint(p,L(i),0);
    M=spatial_dynamics(q,zeros(12,1),p);
    M=T'*M*T;
    h=1e-5;
    a=(gravity(p,L(i),h)-gravity(p,L(i),-h))/(2*h*M(2,2));
    b=M(2,1)/M(2,2);
    % 轮速闭环等效一阶模型，另含一拍命令延迟。标称值由架空小阶跃估算。
    [A,B]=model(a,b,.012,dt);
    [K,~,ev]=dlqr(A,B,diag([.08 .005 100 1 0]),.01);
    G(i,:)=K;
    fprintf('L %.2f mm a %.3f b %.4f rho %.7f gain ',1000*L(i),a,b,max(abs(ev)))
    fprintf(' %.7g',K);fprintf('\n')
    for tau=[.008 .012 .020 .030 .040]
        [A,B]=model(a,b,tau,dt);
        assert(max(abs(eig(A-B*K)))<1)
        x=[0;0;deg2rad(1);0;0];peak=0;
        for j=1:1500
            u=-K*x; peak=max(peak,abs(u)); x=A*x+B*u;
        end
        fprintf('tau %.3f peak %.4f pitch3s %.6f\n',tau,peak,rad2deg(x(3)))
    end
end
% 包括边界外的钳位、四档节点和中间点，供 C 端逐列校验。
grid=sort([.08 L (L(1:end-1)+L(2:end))/2 .15])';
U=interp1(L,G,min(max(grid,L(1)),L(end)));
writematrix([grid U],fullfile(out,'fixed_vectors.csv'));
f=fopen(fullfile(out,'fixed_gains.h'),'wt');
fprintf(f,'/* fixed_leg_lqr.m, 500 Hz, rad and rad/s */\n');
fprintf(f,'static const float fixed_length[]={');fprintf(f,'%.9ef,',L);fprintf(f,'};\n');
fprintf(f,'static const float fixed_gain[][5]={\n');
for i=1:numel(L)
    fprintf(f,'    {');fprintf(f,'%.9ef,',G(i,:));fprintf(f,'},\n');
end
fprintf(f,'};\n');fclose(f);
end

function [T,q]=constraint(p,L,t)
% 使用离地微小间隙去掉轮胎罚力，轮地约束由 T 消元。
q=zeros(12,1);q([8 11])=L;q(3)=p.r+L*cos(t)+.001;q(5)=t;
T=zeros(12,2);
T([1 9 12],1)=[p.r;1;1];
T([1 3 5],2)=[p.r+L*cos(t);-L*sin(t);1];
end

function f=gravity(p,L,t)
[T,q]=constraint(p,L,t);[~,v]=spatial_dynamics(q,zeros(12,1),p);f=T(:,2)'*v;
end

function [A,B]=model(a,b,tau,dt)
% 俯仰加速度 = a * 俯仰 - b * 相对轮角加速度。
Ac=[0 1 0 0 0;0 -1/tau 0 0 1/tau;0 0 0 1 0;0 b/tau a 0 -b/tau;zeros(1,5)];
A=expm(Ac*dt);A(5,:)=0;B=[0;0;0;0;1];
end
