function attitudeApp(parent)
if nargin==0,parent=uifigure('Name','4.3 Attitude Determination','Position',[40 40 1250 780]);end
g=uigridlayout(parent,[3 2]);g.RowHeight={36,'1x',100};g.ColumnWidth={290,'1x'};
h=uilabel(g,'Text','4.3 ATTITUDE DETERMINATION | Independent propagation','FontSize',18,'FontWeight','bold');h.Layout.Column=[1 2];
p=uigridlayout(g,[12 2]);p.Layout.Row=2;p.Scrollable='on';p.RowHeight=repmat({32},1,12);
names={'Initial Y P R (deg)','Body rates p q r (deg/s)','Angular accel (deg/s^2)','Duration (s)','Output step (s)','Relative tolerance','Absolute tolerance'};defaults={'0 0 0','10 5 15','0 0 0','20','0.05','1e-10','1e-12'};ed=cell(7,1);
uilabel(p,'Text','Scenario');uidropdown(p,'Items',{'Combined','Zero','Roll','Pitch singularity','Yaw','Variable rates','Long duration'},'ValueChangedFcn',@(~,e)preset(e.Value));
for k=1:7,uilabel(p,'Text',names{k},'WordWrap','on');ed{k}=uieditfield(p,'text','Value',defaults{k});end
uibutton(p,'Text','Run comparison','ButtonPushedFcn',@run);uibutton(p,'Text','Export MAT','ButtonPushedFcn',@export);
uilabel(p,'Text','Theme');uidropdown(p,'Items',{'Light','Dark'},'ValueChangedFcn',@(~,e)theme(e.Value));
uibutton(p,'Text','Rotate view','ButtonPushedFcn',@(~,~)rotateView());uibutton(p,'Text','Tolerance study','ButtonPushedFcn',@study);
q=uigridlayout(g,[4 2]);q.Layout.Row=2;q.Layout.Column=2;q.RowHeight={'3x',40,45,'2x'};
ax=uiaxes(q);ax.Layout.Column=1; ax.Layout.Row=1; ax2=uiaxes(q);ax2.Layout.Column=2;ax2.Layout.Row=1;
angles=uilabel(q,'Text','Y / P / R: --','FontSize',19,'HorizontalAlignment','center');angles.Layout.Row=2;angles.Layout.Column=[1 2];
bar=uigridlayout(q,[1 4]);bar.Layout.Row=3;bar.Layout.Column=[1 2];bar.ColumnWidth={65,65,'1x',100};
uibutton(bar,'Text','Play','ButtonPushedFcn',@play);uibutton(bar,'Text','Stop','ButtonPushedFcn',@(~,~)stop());sl=uislider(bar,'Limits',[0 20],'MajorTicks',[],'ValueChangedFcn',@(~,e)seek(e.Value),'ValueChangingFcn',@(~,e)seek(e.Value));tl=uilabel(bar,'Text','0 s');
a3=uiaxes(q);a3.Layout.Row=4;a3.Layout.Column=1;a4=uiaxes(q);a4.Layout.Row=4;a4.Layout.Column=2;
status=uitextarea(g,'Editable','off','Value',{'Ready. Rate-driven attitude propagation; no sensor fusion.'});status.Layout.Row=3;status.Layout.Column=[1 2];s=[];F=[];playing=false;dark=false;
 function preset(name)
 d=defaults;switch name,case 'Zero',d{2}='0 0 0';case 'Roll',d{2}='30 0 0';case 'Pitch singularity',d{2}='0 30 0';d{4}='6';case 'Yaw',d{2}='0 0 30';case 'Variable rates',d{3}='1 2 3';case 'Long duration',d{4}='300';end
 for j=1:7,ed{j}.Value=d{j};end
 end
 function args=inputs()
 args=cell(1,7);for j=1:7,v=str2double(strsplit(strtrim(ed{j}.Value)));assert(all(isfinite(v)) && numel(v)==(1+2*(j<=3)),'Invalid input.');args{j}=v;end
 end
 function run(~,~)
 playing=false;try,args=inputs();s=simulateAttitude(args{:});cla(ax,'reset');F=loadF4Model([],ax);title(ax,'Quaternion attitude | reference A');xlabel(ax,'X_A');ylabel(ax,'Y_A');zlabel(ax,'Z_A');view(ax,35,25);rotateView();
 plot(ax2,s.t,s.euler,'LineWidth',1.2);title(ax2,'Euler angles from quaternion (deg)');legend(ax2,{'Yaw','Pitch','Roll'});xlabel(ax2,'Time (s)');
 errPlot=s.err; valid=isfinite(errPlot); errPlot(valid)=max(errPlot(valid),eps); semilogy(a3,s.t,errPlot,'LineWidth',1.2);title(a3,'Pairwise attitude difference (deg)');legend(a3,{'DCM / Q','Euler / Q'});xlabel(a3,'Time (s)');
 semilogy(a4,s.t,max([s.orth s.det s.qnorm],eps),'LineWidth',1.2);title(a4,'Raw numerical residuals');legend(a4,{'DCM orthogonality','DCM determinant','Q norm'});xlabel(a4,'Time (s)');
 sl.Limits=[0 s.t(end)];seek(0);theme(char(string(chooseTheme())));status.Value={sprintf('DCM / quaternion / Euler solver times: %.4g / %.4g / %.4g s | total %.4g s',s.seconds,s.elapsed),sprintf('Max DCM orthogonality %.3e | quaternion norm %.3e | Euler stop time %.5g s (NaN = none)',max(s.orth),max(s.qnorm),s.stop)};
 catch ME,status.Value={ME.message};end
 end
 function v=chooseTheme(),v='Light';if dark,v='Dark';end,end
 function seek(t),if isempty(s)||isempty(F),return;end,[~,i]=min(abs(s.t-t));F.Transform.Matrix=[s.R(:,:,i) zeros(3,1);0 0 0 1];sl.Value=s.t(i);tl.Text=sprintf('%.2f s',s.t(i));angles.Text=sprintf('Y / P / R: %.2f / %.2f / %.2f deg',s.euler(i,:));end
 function play(~,~),if isempty(s)||playing,return;end,playing=true;c=tic;start=sl.Value;if start>=s.t(end),start=0;end,while playing&&isvalid(sl),t=min(s.t(end),start+toc(c));seek(t);drawnow;pause(.02);if t>=s.t(end),break;end,end,playing=false;end
 function stop(),playing=false;end
 function rotateView(),ax.Interactions=[rotateInteraction zoomInteraction];end
 function export(~,~),if isempty(s),return;end,[f,path]=uiputfile('attitude.mat');if isequal(f,0),return;end,save(fullfile(path,f),'s');end
 function study(~,~),try,a=inputs();b=a;b{6}=a{6}/100;b{7}=a{7}/100;x=simulateAttitude(a{:});y=simulateAttitude(b{:});status.Value={sprintf('Baseline / tighter max DCM-Q difference: %.3e / %.3e deg',max(x.err(:,1)),max(y.err(:,1))),sprintf('Baseline / tighter total time: %.4g / %.4g s',x.elapsed,y.elapsed)};catch ME,status.Value={ME.message};end,end
 function theme(v),dark=strcmp(v,'Dark');bg=[.95 .96 .98];fg=[.12 .17 .23];if dark,bg=[.10 .15 .21];fg=[.87 .91 .96];end,for obj={g,p,q,bar},obj{1}.BackgroundColor=bg;end,for obj=[ax ax2 a3 a4],obj.Color=bg;obj.XColor=fg;obj.YColor=fg;obj.ZColor=fg;obj.Title.Color=fg;end,labels=findall(g,'Type','uilabel');for j=1:numel(labels),labels(j).FontColor=fg;end,end
end
