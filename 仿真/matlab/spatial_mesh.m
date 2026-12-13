function mesh=spatial_mesh
file=fopen(fullfile(fileparts(mfilename('fullpath')),'输入','spatial_mesh.bin'),'rb','ieee-le');
for j=1:11
    n=fread(file,2,'uint32');
    mesh(j).V=fread(file,[3 n(1)],'single')';
    mesh(j).F=fread(file,[3 n(2)],'uint32')';
    mesh(j).C=fread(file,[3 n(2)],'uint8')'/255;
end
fclose(file);
end
