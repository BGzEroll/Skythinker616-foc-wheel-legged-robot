function worst=settle_multirate(a,b,tau,K,lag,offset,lead)
if nargin<7,lead=0;end
% 时刻 t 的命令使用延迟后的姿态和插值后的编码器；命令在下一拍进入轮速环。
F=[0 1 0 0 0;0 -1/tau 0 0 1/tau;0 0 0 1 0;0 b/tau a 0 -b/tau;zeros(1,5)];
% 可选的速度指令超前。第六维为指令低通分量，超前支路只进入速度执行器。
if lead
    rate=-log(63/64)/.00005;
    F=[F zeros(5,1);0 0 0 0 rate -rate];
    F(:,5:6)=F(:,5:6)+lead*[F(1:4,5);0;0]*[1 -1];
end
A=expm(F*.001); M=eye(6+4*15+(lead~=0));
for t=0:9
    X=M(1:5,:); I=M(6,:);
    if lead
        state=A*[X;M(end,:)];
        Y=state(1:5,:); tail=[M(7:end-5,:);state(6,:)];
    else
        Y=A*X; tail=M(7:end-4,:);
    end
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
    M=[Y;I;X(1:4,:);tail];
end
worst=max(abs(eig(M)))^(1/5);
end
