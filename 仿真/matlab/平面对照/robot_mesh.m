function [mesh,X,Z,A]=robot_mesh(T)
% 顶点以各组的关节为原点，角度取相对于 CAD 的转角。
p=real_params;
k=p.h+p.a*cosd(p.flex); knee=p.r+p.b*sind(p.shin);
P=[0 p.r+p.L;k knee;-k knee;k knee;-k knee;0 p.r];
zero=deg2rad([0 -p.flex 180+p.flex p.shin-180 -p.shin 0]);
file=fopen(fullfile(fileparts(fileparts(mfilename('fullpath'))),'输入','cad_mesh.bin'),'rb','ieee-le');
for j=1:6
    n=fread(file,2,'uint32');
    mesh(j).V=fread(file,[3 n(1)],'single')'-[P(j,1) 0 P(j,2)];
    mesh(j).F=fread(file,[3 n(2)],'uint32')';
    mesh(j).C=fread(file,[3 n(2)],'uint8')'/255;
end
fclose(file);
A=[T.phi T.frontAngle T.rearAngle T.frontLower T.rearLower ...
    T.wheelAngle-T.wheelAngle(1)]-zero;
x=T.bodyX+[1 -1].*p.h.*cos(T.phi)+p.a*cos(A(:,2:3)+zero(2:3));
z=T.bodyY+[1 -1].*p.h.*sin(T.phi)+p.a*sin(A(:,2:3)+zero(2:3));
X=[T.bodyX x x T.x];
Z=[T.bodyY z z T.axleY];
end
