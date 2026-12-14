function vmc_height
% 低位实测收敛增益及大行程时的灵敏度扫描。b 包含关节柔度影响。
g=readmatrix(fullfile('结果','回稳','settle_gains.csv'));
K=[g(163,10:15);g(12,10:15)];
for b=[.16 .19 .22]
    [A,B]=plant(55,b,.015,.002);
    for k=[.25 .5 .75]
        for w=[1 3 8 16]
            d=[0;k;0;0;0;0];
            K(end+1,:)=dlqr(A,B,diag([.10 .001 10 .05 0 w])+.2*(d*d'),.2,-.2*d);
        end
    end
end
% 追加两组增益之间的九个点，复核中间姿态。
for x=.1:.1:.9
    K(end+1,:)=K(1,:)+(K(7,:)-K(1,:))*x*x*(3-2*x);
end
% 分别统计高位和低位。角速度与编码器插值同实车。
R=[];
for j=1:size(K,1)
    worst=zeros(1,7);
    for a=[42 65]
        for tau=[.009 .016 .030]
            for lag=[6 8 10]
                for offset=0:1
                    i=0;
                    for b=[.14 .16 .18 .2 .22 .25 .30]
                        i=i+1;
                        worst(i)=max(worst(i),multirate(a,b,tau,K(j,:),lag,offset));
                    end
                end
            end
        end
    end
    R(end+1,:)=[j K(j,:) worst];
end
writematrix(R,fullfile('结果','回稳','vmc_height.csv'))
end
function [A,B]=plant(a,b,tau,h)
F=[0 1 0 0 0 0;0 -1/tau 0 0 1/tau 0;0 0 0 1 0 0;0 b/tau a 0 -b/tau 0;zeros(1,6);1 0 1 0 0 0];
A=expm(F*h); A(5,:)=0; B=[0;0;0;0;1;0];
end

function worst=multirate(a,b,tau,K,lag,offset)
% 时刻 t 的命令使用延迟后的姿态和插值后的编码器；命令在下一拍进入轮速环。
F=[0 1 0 0 0;0 -1/tau 0 0 1/tau;0 0 0 1 0;0 b/tau a 0 -b/tau;zeros(1,5)];
A=expm(F*.001); M=eye(6+4*15);
for t=0:9
    X=M(1:5,:); Y=A*X; I=M(6,:);
    if mod(t,2)==0
        age=mod(t+offset,5);
        j=6+4*(lag+age-1);
        z=X; z(3:4,:)=M(j+(3:4),:);
        for k=1:2
            delay=8+age;
            j=6+4*(2*floor(delay/2)-1)+k;
            z(k,:)=M(j,:);
            if mod(delay,2),z(k,:)=(z(k,:)+M(j+8,:))/2;end
        end
        Y(5,:)=-K*[z;I]; I=I+.002*(z(1,:)+z(3,:));
    end
    M=[Y;I;X(1:4,:);M(7:end-4,:)];
end
worst=max(abs(eig(M)))^(1/5);
end
