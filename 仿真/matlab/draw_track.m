function draw_track(ax,course,p)
spatial=nargin==3;
navy=[.09 .18 .29];teal=[0 .47 .51]; gold=[.96 .60 .12];
if course
    a=-.115; b=.815; view(ax,9,13);
else
    a=-.16; b=.56; view(ax,22,19);
end
xlim(ax,[a b]);ylim(ax,[-.16 .16]);zlim(ax,[-.016 .235]);
patch(ax,[a b b a],[-.14 -.14 .14 .14],[0 0 0 0],[.91 .94 .97],'EdgeColor','none')
for i=ceil(a*20):floor(b*20)
    x=i*.05;
    plot3(ax,x*[1 1],[-.14 .14],[0 0]+.0002,'Color',[.75 .81 .87]);
    if mod(i,2)==0
        text(ax,x,-.155,0,sprintf('%.0f',x*1000),'HorizontalAlignment','center','Color',navy)
    end
end
plot3(ax,[a b],[-.14 -.14],[0 0]+.0005,'Color',teal,'LineWidth',2)
if ~course,return,end
if spatial,c=p;else,c=course_spec;end
% 横梁及其两根支柱，前柱透明以便观察车体。
x=c.gate; h=c.clearance;
boxPatch([x 0 h+.008],[c.width .28 .016],gold,.85)
for s=[-1 1]
    boxPatch([x s*.13 h/2],[.018 .012 h],navy,.55+.4*s)
end
plot3(ax,[x x],[-.135 .135],[h h],'Color',[.66 .33 .04],'LineWidth',1.3)
tag(x,h+.044,sprintf('限高  %.0f mm',h*1000),navy)
if spatial
    X=linspace(p.road(1),p.road(4),101);
    Z=arrayfun(@(x)spatial_road(x,.09,p),X);
    surf(ax,[X;X],[0;.14]*ones(size(X)),[Z;Z],'FaceColor',gold,'EdgeColor','none')
    for y=[0 .14]
        patch(ax,X,y*ones(size(X)),Z,[.78 .37 .06],'EdgeColor','none')
    end
    tag(mean(p.road),.204,'左轮坡台  +10 mm',navy)
else
r=c.road;
for j=1:3
    ab=r(j:j+1,:);
    patch(ax,ab([1 2 2 1],1),[-.14 -.14 .14 .14],ab([1 2 2 1],2),...
        gold,'EdgeColor',[.76 .38 .04],'FaceAlpha',.86)
end
patch(ax,r(:,1),-.14*ones(4,1),r(:,2),[.70 .34 .07],'EdgeColor','none')
tag(mean(r(:,1)),h+.044,sprintf('坡台  +%.0f mm',max(r(:,2))*1000),navy)
end
for edge=[0 .648]
    plot3(ax,[edge edge],[-.14 .14],[.001 .001],'Color',teal,'LineWidth',2)
end
tag(0,.204,'起点',teal);tag(.648,.204,'折返',teal)
    function tag(x,z,str,color)
        text(ax,x,.10,z,str,'FontSize',11,'FontWeight','bold','HorizontalAlignment','center','Color',color)
    end
    function boxPatch(center,dims,color,alpha)
        V=[-1 -1 -1;1 -1 -1;1 1 -1;-1 1 -1;-1 -1 1;1 -1 1;1 1 1;-1 1 1].*dims/2+center;
        patch(ax,'Vertices',V,'Faces',[1 2 3 4;5 6 7 8;1 2 6 5;2 3 7 6;3 4 8 7;4 1 5 8],...
            'FaceColor',color,'FaceAlpha',alpha,'EdgeColor','none')
    end
end
