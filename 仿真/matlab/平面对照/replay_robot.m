function f=replay_robot(T,loop)
% replay_robot('course',true) 自动循环。使用已求解的轨迹，不重复积分。
root=fileparts(fileparts(mfilename('fullpath')));
addpath(root,'-end')  % 两种回放共用 draw_track
if nargin==0,T='drive';end
if ischar(T)||isstring(T),S=load(fullfile(root,'结果','平面',[char(T) '.mat']),'T');T=S.T;end
jump=ismember('groundN',T.Properties.VariableNames);
close(findobj(groot,'Tag','SkyReplay'))
course=ismember('legTarget',T.Properties.VariableNames);
if nargin<2,loop=course;end
[mesh,X,Z,A]=robot_mesh(T);
navy=[.09 .18 .29]; teal=[.00 .47 .51];
if jump
    heading='障碍往返  /  穿梁、爬坡与起跳';
    marks=[0 2.5 3.8 5.5 7.1 8.4 10 11.3 14];
    words={'收腿','穿梁','爬坡','折返','倒车','穿梁','停车','跳跃','结束'};
elseif course
    heading='障碍往返  /  下蹲穿梁与爬坡';
    marks=[0 2.5 3.8 5.5 7.1 8.4 10 12];
    words={'收腿','穿梁','爬坡','折返','倒车过坡','穿梁','复位','结束'};
else
    heading='平路启停  /  实车 CAD 回放';
    marks=[0 1 3 5];words={'扶正','起步','停车','结束'};
end
f=figure('Name',['轮腿车 | ' heading],'Color','w','NumberTitle','off',...
    'WindowStyle','normal','Position',[50 60 1100 652],'Tag','SkyReplay');
movegui(f,'center')
ax=axes(f,'Position',[.025 .225 .95 .575]);hold(ax,'on');axis(ax,'equal');
axis(ax,'off');axis(ax,'vis3d');draw_track(ax,course)
road=ax.Children;
for j=1:6
    H(j)=hgtransform('Parent',ax);
    patch('Parent',H(j),'Vertices',mesh(j).V,'Faces',mesh(j).F,...
        'FaceVertexCData',mesh(j).C,'FaceColor','flat','EdgeColor','none','FaceLighting','gouraud',...
        'AmbientStrength',.55,'DiffuseStrength',.65,'SpecularStrength',.12);
end
camlight(ax,'headlight');camlight(ax,'left')
if course,camzoom(ax,2.25);else,camzoom(ax,1.55);end
label=@(x,y,w,h,s,sz)uicontrol(f,'Style','text','Units','normalized','Position',[x y w h],...
    'BackgroundColor','w','ForegroundColor',navy,'FontSize',sz,'FontName','Microsoft YaHei',...
    'String',s,'HorizontalAlignment','left');
headingText=label(.04,.90,.60,.076,heading,18);
status=label(.66,.9,.32,.06,'',13);
readout=label(.04,.825,.94,.07,'',12);
set(readout,'ForegroundColor',teal)
play=uicontrol(f,'Style','togglebutton','Units','normalized','Position',[.04 .128 .105 .067],...
    'String','播放','Callback',@toggle,'FontSize',11);
cycle=uicontrol(f,'Style','checkbox','Units','normalized','Position',[.165 .13 .125 .061],...
    'String','循环播放','Value',loop,'BackgroundColor','white','FontSize',11);
rate=uicontrol(f,'Style','popupmenu','Units','normalized','Position',[.29 .125 .095 .06],...
    'String',{'0.25 倍','0.5 倍','1 倍','2 倍'},'Value',3,'FontSize',10,'Callback',@resetClock);
slider=uicontrol(f,'Style','slider','Units','normalized','Position',[.42 .148 .535 .031],...
    'Min',1,'Max',height(T),'Value',1,'Callback',@seek,'SliderStep',[1 20]/(height(T)-1));
first=1;last=height(T);clockAxis=T.t;detail=false;
if jump
    % 将蹬伸和落地之间的 0.45 s 延展到 4.5 s，保留求解器时间读数。
    clockAxis=T.t+9*min(.45,max(0,T.t-11.10));
    only=uicontrol(f,'Style','checkbox','Units','normalized','Position',[.04 .032 .157 .065],...
        'String','只看跳跃','Value',0,'Callback',@selectRange,'BackgroundColor','white','FontSize',11);
    hint=label(.195,.034,.19,.055,'起跳段自动慢放 × 0.1',10);
    hint.ForegroundColor=teal;
    focus=jump_view(f,T,navy,teal);
    set([focus.ax.Children;focus.plot.Children],'Visible','off');focus.plot.Visible='off';
    detailScene=focus.ax.Children;
end
for j=1:numel(marks)
    h=label(.38+.53*marks(j)/T.t(end),.015,.08,.104,sprintf('%g s\n%s',marks(j),words{j}),9);
    h.HorizontalAlignment='center';ticks(j)=h;
end
rates=[.25 .5 1 2]; offset=0; clk=tic;
movieTimer=timer('Name','SkyPlayback','ExecutionMode','fixedRate','Period',.06,...
    'BusyMode','drop','TimerFcn',@tick);
f.DeleteFcn=@cleanup;
show(1)
if loop,play.Value=1;toggle();end
    function selectRange(~,~)
        if only.Value
            first=find(T.t>=10.35,1); last=find(T.t>=12.65,1);
            set(ticks,'Visible','off')
            limits=[10.35 10.92 11.31 11.65 12.65];
            captions={'预蹲','蓄力','腾空','缓冲','复位'};
        else
            first=1;last=height(T);limits=marks;captions=words;
        end
        for k=1:numel(limits)
            ticks(k).Position(1)=.38+.53*(limits(k)-T.t(first))/(T.t(last)-T.t(first));
            ticks(k).String=sprintf('%g s\n%s',limits(k),captions{k});
            ticks(k).Visible='on';
        end
        set(slider,'Min',first,'Max',last,'Value',first,'SliderStep',[1 20]/(last-first))
        show(first);resetClock()
        if ~play.Value,play.String='播放';end
    end
    function show(i)
        if jump
            target=T.t(i)>=10.35 && T.t(i)<=12.65;
            if target~=detail
                detail=target;
                if detail
                    set(road,'Visible','off');set(H,'Parent',focus.ax);
                    set(detailScene,'Visible','on');set(focus.plot.Children,'Visible','on');
                    focus.plot.Visible='on';headingText.String='原地跳跃  /  侧面特写';
                else
                    set(H,'Parent',ax);set(road,'Visible','on');
                    set(detailScene,'Visible','off');set(focus.plot.Children,'Visible','off');
                    focus.plot.Visible='off';headingText.String=heading;
                end
            end
        end
        for ix=1:6
            H(ix).Matrix=makehgtform('translate',[X(i,ix) 0 Z(i,ix)],'yrotate',-A(i,ix));
        end
        slider.Value=i;
        readout.String=sprintf('时间  %5.2f s     轮轴速度  %+.3f m/s     俯仰  %+.2f°     位移  %+.1f mm     腿长  %.1f mm',...
            T.t(i),T.speed(i),T.pitchDeg(i),T.travel(i)*1000,T.length(i)*1000);
        status.String=sprintf('轮轴高度  %.1f mm',1000*T.axleY(i));
        if detail
            tNow=T.t(i);gap=max(0,T.gap(i))*1000;
            focus.pin.Value=tNow;set(focus.dot,'XData',tNow,'YData',gap)
            if gap>.01 && T.groundN(i)<1e-4,phase='腾空';
            elseif tNow<11.15,phase='预蹲';
            elseif tNow<11.30,phase='蹬伸';
            elseif tNow<11.68,phase='缓冲';
            else,phase='复位';end
            status.String=sprintf('%s    离地  %.1f mm',phase,gap);
            focus.info.String=sprintf('地面法向力  %.1f N',T.groundN(i));
        elseif course && isfinite(T.gateGap(i))
            status.String=sprintf('横梁下净空  %+.1f mm',T.gateGap(i)*1000);
        end
        drawnow limitrate nocallbacks
    end
    function resetClock(varargin)
        offset=clockAxis(round(slider.Value)); clk=tic;
    end
    function seek(~,~)
        play.Value=0;toggle();show(round(slider.Value))
    end
    function toggle(varargin)
        if play.Value
            if round(slider.Value)==last,show(first);end
            resetClock();play.String='暂停';start(movieTimer)
        else
            stop(movieTimer);play.String='播放';
        end
    end
    function tick(~,~)
        t=offset+toc(clk)*rates(rate.Value);
        if t>=clockAxis(last)
            if cycle.Value
                t=clockAxis(first)+mod(t-clockAxis(first),clockAxis(last)-clockAxis(first));offset=t;clk=tic;
            else
                show(last);play.Value=0;toggle();play.String='重播';return
            end
        end
        [~,i]=min(abs(clockAxis-t));show(i)
    end
    function cleanup(~,~)
        stop(movieTimer);delete(movieTimer)
    end
end
