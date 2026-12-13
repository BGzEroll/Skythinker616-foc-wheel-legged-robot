function f=replay_spatial(S,loop)
% 双侧独立运动回放。横梁、左侧坡台和坐标均使用求解时的尺寸。
if nargin<1,data=load(fullfile(fileparts(mfilename('fullpath')),'结果','三维','spatial.mat'),'S');S=data.S;end
if nargin<2,loop=true;end
close(findobj(groot,'Tag','SkyReplay'));close(findobj(groot,'Tag','SkyReport'))
navy=[.08 .17 .27];teal=[.01 .45 .48];amber=[.87 .36 .08];
idx=S.frames; t=S.t(idx); p=S.p; mesh=spatial_mesh;
f=figure('Name','轮腿车 | 三维多体仿真','Color','w','NumberTitle','off',...
    'WindowStyle','normal','Position',[45 45 1180 710],'Tag','SkyReplay');
movegui(f,'center')
label=@(x,y,w,h,str,sz,col)uicontrol(f,'Style','text','Units','normalized',...
    'Position',[x y w h],'String',str,'FontSize',sz,'FontName','Microsoft YaHei',...
    'HorizontalAlignment','left','ForegroundColor',col,'BackgroundColor','white');
titleTxt=label(.035,.907,.64,.07,'',18,navy);
timeTxt=label(.72,.91,.27,.055,'',13,teal);
sensor=label(.036,.846,.96,.055,'',11,navy);
ax=axes(f,'Position',[.015 .345 .97 .49]); hold(ax,'on');axis(ax,'equal');axis(ax,'off')
draw_track(ax,true,p);view(ax,9,13);axis(ax,'vis3d');camzoom(ax,1.00);
track=ax.Children;
for j=1:11
    H(j)=hgtransform('Parent',ax);
    patch('Parent',H(j),'Vertices',mesh(j).V,'Faces',mesh(j).F,...
        'FaceVertexCData',mesh(j).C,'FaceColor','flat','EdgeColor','none',...
        'FaceLighting','gouraud','AmbientStrength',.53,'DiffuseStrength',.66,'SpecularStrength',.1);
end
camlight(ax,'headlight');camlight(ax,'left')
detail=axes(f,'Position',[.06 .36 .88 .46]);hold(detail,'on')
axis(detail,'equal');axis(detail,'off');axis(detail,'vis3d')
xlim(detail,[-.155 .155]);ylim(detail,[-.16 .16]);zlim(detail,[-.012 .205]);
patch(detail,[-.3 .3 .3 -.3],[-.14 -.14 .14 .14],[0 0 0 0],[.87 .92 .96],'EdgeColor','none')
plot3(detail,[-.3 .3],[-.14 -.14],[0 0],'Color',teal,'LineWidth',2)
view(detail,12,2);camlight(detail,'headlight');camlight(detail,'left');camzoom(detail,.61)
plot3(detail,[-.07 .07],[-.106 -.106],[0 0],'Color',amber,'LineWidth',2)
floorItems=detail.Children;set(floorItems,'Visible','off')
front=axes(f,'Position',[.06 .36 .88 .46]);hold(front,'on')
axis(front,'equal');axis(front,'off');axis(front,'vis3d')
xlim(front,[.30 .66]);ylim(front,[-.18 .18]);zlim(front,[-.01 .205])
patch(front,[.25 .75 .75 .25],[-.14 -.14 .14 .14],[0 0 0 0],[.86 .91 .95],'EdgeColor','none')
x=linspace(.38,.58,101);z=arrayfun(@(u)spatial_road(u,.09,p),x);
surf(front,[x;x],[0;.14]*ones(size(x)),[z;z],'FaceColor',[1 .59 .1],'EdgeColor','none')
patch(front,x,zeros(size(x)),z,amber,'EdgeColor','none')
view(front,72,6);camlight(front,'headlight');camlight(front,'left');camzoom(front,.64)
slopeItems=front.Children;set(slopeItems,'Visible','off')
plots={'左右轮轴下伸量   /   mm','车身侧倾   /   °','双轮离地间隙   /   mm'};
Y={1000*S.q(idx,[8 11]),rad2deg(S.q(idx,4)),1000*max(0,min(S.left(idx,4),S.right(idx,4)))};
for a=1:3
    g=axes(f,'Position',[.055+.326*(a-1) .175 .275 .134]);
    hold(g,'on');box(g,'off');grid(g,'on');g.GridAlpha=.1;g.XColor=navy;g.YColor=navy;
    plot(g,t,Y{a}(:,1),'Color',teal,'LineWidth',1.6)
    if a==1
        plot(g,t,Y{a}(:,2),'--','Color',amber,'LineWidth',1.4)
        legend(g,{'左','右'},'Location','south','Orientation','horizontal','Box','off','FontSize',8,'AutoUpdate','off');
    end
    title(g,plots{a},'Color',navy,'FontSize',11)
    if a==3,xlim(g,[11.15 11.45]);else,xlim(g,[0 14]);end
    if a==1,ylim(g,[70 123]);elseif a==2,ylim(g,[-.25 .25]);else,ylim(g,[-1 15]);end
    pin(a)=xline(g,0,'-','Color',[.28 .37 .46],'LineWidth',1.3);
end
control=@(kind,x,w,str,cb)uicontrol(f,'Style',kind,'Units','normalized','Position',[x .043 w .065],...
    'String',str,'FontSize',10,'Callback',cb);
play=control('togglebutton',.034,.084,'播放',@toggle);
cycle=control('checkbox',.13,.082,'循环播放',[]);cycle.Value=loop;cycle.BackgroundColor='w';
range=control('popupmenu',.22,.108,{'全程','单侧爬坡','只看跳跃'},@selectRange);
rate=control('popupmenu',.34,.085,{'0.25 倍','0.5 倍','1 倍','2 倍'},@resetClock);rate.Value=3;
slider=control('slider',.445,.52,'',@seek);
slider.Position=[.445 .066 .52 .032];
first=1; last=numel(t); speeds=[.25 .5 1 2]; offset=0; clk=tic; zoomed=false;
clockAxis=t+9*min(.36,max(0,t-11.10));
tm=timer('Name','SkyPlayback','ExecutionMode','fixedRate','Period',.05,'BusyMode','drop','TimerFcn',@tick);
f.DeleteFcn=@cleanup;
selectRange()
if loop,play.Value=1;toggle();end
    function selectRange(varargin)
        bands=[0 14;2.60 4.15;10.40 12.60];
        first=find(t>=bands(range.Value,1),1);last=find(t<=bands(range.Value,2),1,'last');
        set(slider,'Min',first,'Max',last,'Value',first,'SliderStep',[1 20]/(last-first));
        show(first);resetClock();
    end
    function show(k)
        i=idx(k); now=t(k);
        zoom=now>=10.4 && now<=12.60;
        onSlope=S.left(i,1)>.355 && S.left(i,1)<.605;
        camera=zoom+2*onSlope;
        if camera~=zoomed
            zoomed=camera;
            set([floorItems;slopeItems;track],'Visible','off')
            if zoom
                set(floorItems,'Visible','on');set(H,'Parent',detail)
            elseif onSlope
                set(slopeItems,'Visible','on');set(H,'Parent',front)
            else
                set(track,'Visible','on');set(H,'Parent',ax)
            end
        end
        for j=1:11,H(j).Matrix=S.pose(:,:,j,k);end
        for j=1:3,pin(j).Value=now;end
        slider.Value=k;
        d=min(S.left(i,4),S.right(i,4))*1000;
        if zoom
            msg=sprintf('原地跳跃    /    双轮离地 %.1f mm',max(0,d));
        elseif isfinite(S.beam(k))
            msg=sprintf('收腿穿梁    /    包围盒净空 %.1f mm',S.beam(k)*1000);
        elseif onSlope
            msg=sprintf('左轮过坡 · 前视    /    左右伸长差 %.1f mm',abs(S.q(i,8)-S.q(i,11))*1000);
        else
            msg='轮腿车    /    三维五连杆与双轮接触';
        end
        titleTxt.String=msg;
        slow='';if now>=11.1 && now<=11.46,slow='    慢放 ×0.1';end
        timeTxt.String=sprintf('%5.2f  /  14 s%s',now,slow);
        sensor.String=sprintf(['纵向位置  %+.0f mm      侧倾  %+.2f°      俯仰  %+.2f°      偏航  %+.2f°' ...
            '      左轮支撑  %.2f N      右轮支撑  %.2f N'],S.q(i,1)*1000,rad2deg(S.q(i,4:6)),S.left(i,5),S.right(i,5));
        drawnow limitrate nocallbacks
    end
    function resetClock(varargin)
        offset=clockAxis(round(slider.Value));clk=tic;
    end
    function seek(varargin)
        play.Value=0;toggle();show(round(slider.Value));
    end
    function toggle(varargin)
        if play.Value
            if round(slider.Value)==last,show(first);end
            resetClock();play.String='暂停';start(tm);
        else
            stop(tm);play.String='播放';
        end
    end
    function tick(varargin)
        tau=offset+toc(clk)*speeds(rate.Value);
        if tau>=clockAxis(last)
            if ~cycle.Value,show(last);play.Value=0;toggle();return,end
            offset=clockAxis(first);clk=tic;tau=offset;
        end
        [~,k]=min(abs(clockAxis-tau));show(k)
    end
    function cleanup(varargin)
        stop(tm);delete(tm)
    end
end
