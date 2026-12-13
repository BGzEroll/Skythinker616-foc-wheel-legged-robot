function [S,metrics]=spatial_report(S,tag,out)
% 保存每个积分步的轨迹。每 5 ms 计算一次用于回放的齐次变换。
t=S.t; p=S.p; q=S.q;
N=S.left(:,5)+S.right(:,5); gap=min(S.left(:,4),S.right(:,4));
[peak,ix]=max(gap); lift=find(N(1:ix)>0,1,'last')+1;
touch=ix-1+find(N(ix:end)>0,1);
frames=(1:round(.005/t(2)):numel(t))'; S.frames=frames;
S.pose=zeros(4,4,11,numel(frames));
mesh=spatial_mesh; beam=inf(size(frames)); side=beam;
com=zeros(numel(frames),3);
for j=1:11
    V=mesh(j).V;
    box{j}=dec2bin(0:7,3)-'0';
    box{j}=box{j}.*(max(V)-min(V))+min(V);
end
for k=1:numel(frames)
    i=frames(k);
    [~,~,~,~,A]=spatial_dynamics(q(i,:)',S.v(i,:)',p);
    S.pose(:,:,:,k)=A;
    for j=1:11
        com(k,:)=com(k,:)+p.m(j)*(A(1:3,:,j)*[p.c(:,j);1])'/p.mass;
        % 将刚体参考包围盒转到当前姿态，按横梁宽度筛选。取整个盒顶作为保守上界。
        if abs(q(i,1)-p.gate)<.16
            U=box{j}*A(1:3,1:3,j)'+A(1:3,4,j)';
            if min(U(:,1))<=p.gate+p.width/2 && max(U(:,1))>=p.gate-p.width/2
                beam(k)=min(beam(k),p.clearance-max(U(:,3)));
                side(k)=min(side(k),.124-max(abs(U(:,2))));
            end
        end
    end
end
flight=frames>=lift & frames<touch;
fit=polyfit(t(frames(flight))-t(lift),com(flight,3),2);
S.com=com; S.beam=beam; S.beam(isinf(beam))=NaN;
road=t<10;
metrics=table(t(2)*1000,min(beam)*1000,min(side)*1000,max(abs(q(road,8)-q(road,11)))*1000,...
    max(abs(rad2deg(q(:,4)))),max(abs(rad2deg(q(:,5)))),max(abs(rad2deg(q(:,6)))),...
    min(S.left(road,5)),min(S.right(road,5)),1000*peak,t(ix),1000*(t(touch)-t(lift)),...
    max(N(touch:end)),2*fit(1),1000*q(end,1),1000*q(end,2),...
    'VariableNames',{'dt_ms','gate_mm','side_mm','legDiff_mm','roll_deg','pitch_deg','yaw_deg',...
    'leftMin_N','rightMin_N','peak_mm','peak_s','air_ms','landing_N','ballistic_m_s2','endX_mm','endY_mm'});
disp(metrics)
assert(all(isfinite([S.q S.v]),'all') && all(abs(S.tau)<=p.limit','all'))
assert(min(beam)>0 && min(side)>0 && peak>0 && abs(2*fit(1)+p.g)<.1)
if nargin<3,out=fullfile(fileparts(mfilename('fullpath')),'结果','三维');end
tag=fullfile(out,tag);
writetable(metrics,[tag '_metrics.csv'])
X=array2table([t q S.v S.tau S.left S.right S.target S.xRef S.speed],...
   'VariableNames',{'t','x','y','z','roll','pitch','yaw','uL','dL','spinL','uR','dR','spinR',...
   'vx','vy','vz','wx','wy','wz','duL','ddL','wL','duR','ddR','wR',...
   'frontL','rearL','wheelL','frontR','rearR','wheelR',...
   'xL','yL','zL','gapL','normalL','slipL','xR','yR','zR','gapR','normalR','slipR',...
   'legRef','xRef','speedRef'});
writetable(X,[tag '.csv'])
save([tag '.mat'],'S','metrics')
end
