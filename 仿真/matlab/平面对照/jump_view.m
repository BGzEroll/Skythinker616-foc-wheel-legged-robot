function viewData=jump_view(f,T,navy,teal)
% 跳跃特写和轮地间隙。窗口内复用同一组求解轨迹与 CAD 图元。
a=axes(f,'Position',[.038 .28 .415 .526]);
hold(a,'on');axis(a,'equal');axis(a,'off');axis(a,'vis3d')
view(a,5,4);xlim(a,[-.137 .137]);ylim(a,[-.135 .135]);zlim(a,[-.015 .234])
patch(a,[-.14 .14 .14 -.14],[-.13 -.13 .13 .13],[0 0 0 0],[.86 .91 .95],'EdgeColor','none')
plot3(a,[-.13 .13],[-.13 -.13],[0 0],'Color',teal,'LineWidth',2)
camlight(a,'headlight');camlight(a,'left');camzoom(a,1.55)
plotAx=axes(f,'Position',[.53 .365 .406 .325]);hold(plotAx,'on');
plot(plotAx,T.t,1000*max(T.gap,0),'Color',teal,'LineWidth',2.4)
xlim(plotAx,[11.08 11.57]);ylim(plotAx,[-1 5*ceil(200*max(T.gap))+2])
grid(plotAx,'on');plotAx.GridAlpha=.12;plotAx.XColor=navy;plotAx.YColor=navy;
xlabel(plotAx,'仿真时间 / s');ylabel(plotAx,'离地高度 / mm')
pin=xline(plotAx,11.1,'--','Color',navy);
dot=plot(plotAx,11.1,0,'o','MarkerFaceColor',[.96 .52 .07],'MarkerEdgeColor','white','MarkerSize',10);
info=title(plotAx,'轮胎离地高度','Color',navy,'FontSize',12);
viewData=struct('ax',a,'plot',plotAx,'dot',dot,'pin',pin,'info',info);
end
