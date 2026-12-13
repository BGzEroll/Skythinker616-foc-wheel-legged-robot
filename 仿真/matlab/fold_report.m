function fold_report(folder)
% 按支架 RAM 程序的拍号重建关节目标，核对两次全行程试验。
if nargin==0
    folder=fullfile(fileparts(mfilename('fullpath')),'输入','低姿态');
end
p=readtable(fullfile(folder,'fold_plans.csv'),TextType="string");
figure('Color','w','Position',[100 100 1040 640]);
tiledlayout(2,2,'TileSpacing','compact');
names=["左前 S1","左后 S2","右前 S4","右后 S5"];
for name=["fold6","fold8"]
    r=p(p.file==name,:);
    d=readtable(fullfile(folder,name+".csv"));
    assert(height(d)==r.ticks && r.off==1 && r.reason==0 && all(d.valid==15));
    origin=r{1,"start"+[1 2 4 5]};
    goal=r{1,"goal"+[1 2 4 5]};
    k=(0:r.ticks-1)';
    f=min(r.move,max(0,min(k,r.ticks-1-k)-350));
    ref=origin+fix(f.*(goal-origin)/r.move);
    measured=d{:,["s1","s2","s4","s5"]};
    errorDeg=(measured-ref)*360/4096;
    plateau=k>=350+r.move+floor(r.hold/2) & k<350+r.move+r.hold;
    fprintf('%s max abs mean %.5f deg, max std %.5f deg, max tracking error %.4f deg\n',...
        name,max(abs(mean(errorDeg(plateau,:)))),max(std(errorDeg(plateau,:),1)),max(abs(errorDeg),[],'all'));
    for j=1:4
        ax=nexttile(j);
        if name=="fold6"
            plot(ax,k/500,(ref(:,j)-goal(j))*360/4096,'k--','LineWidth',1.6);
            hold(ax,'on'); grid(ax,'on'); title(ax,names(j));
            xlabel(ax,'时间 (s)'); ylabel(ax,'相对收腿终点的角度 (°)');
        end
        plot(ax,d.us/1e6,(measured(:,j)-goal(j))*360/4096,'LineWidth',1);
        if j==1 && name=="fold8"
            legend(ax,'首次指令','首次实测','复测','Location','southeast');
        end
    end
end
sgtitle('支架收腿实测  |  3.12 秒收腿 · 2.20 秒保持 · 3.12 秒放回');
end
