function kinematicsApp(parent)
% V7: prescribed rigid-body kinematics dashboard; A inertial, B body.
if nargin==0,parent=uifigure('Name','Aerospace Dynamics | 4.2','Position',[40 40 1250 780]);end
root=fileparts(mfilename('fullpath')); addpath(fullfile(root,'pack'),fullfile(root,'Aircraft_Model'));
g=uigridlayout(parent,[3 2]); g.RowHeight={34,'1x',78}; g.ColumnWidth={290,'1x'};
h=uilabel(g,'Text','4.2  KINEMATICS OF CHANGING TIMES','FontSize',19,'FontWeight','bold'); h.Layout.Column=[1 2];
p=uigridlayout(g,[21 2]); p.Layout.Row=2;p.Layout.Column=1;p.Scrollable='on';p.RowHeight=repmat({32},1,21);p.ColumnWidth={'1x','1x'};
uilabel(p,'Text','Scenario'); scenario=uidropdown(p,'Items',{'Custom','Straight','Circle','Helix','Combined','Accelerated','Variable yaw'},'ValueChangedFcn',@(~,e)preset(e.Value));
names={'Yaw Pitch Roll (deg)','Initial position A (m)','Initial velocity B (m/s)','Velocity component rate B (m/s^2)','Body rates p q r (deg/s)','Duration (s)','Output step max (s)','Component jerk B (m/s^3)','Angular accel B (deg/s^2)','Fixed point offset B (m)','Relative tolerance','Absolute tolerance'};
defaults={'0 0 0','0 0 0','20 0 0','0 0 0','0 0 15','10','0.05','0 0 0','0 0 0','0 0 0','1e-10','1e-12'}; edits=cell(12,1);
for k=1:12,uilabel(p,'Text',names{k},'WordWrap','on');edits{k}=uieditfield(p,'text','Value',defaults{k},'ValueChangedFcn',@(~,~)markCustom());end
uibutton(p,'Text','Run','ButtonPushedFcn',@run);uibutton(p,'Text','Export MAT','ButtonPushedFcn',@export);
uilabel(p,'Text','Playback speed');speed=uidropdown(p,'Items',{'0.5','1','2','4'},'Value','1');
uilabel(p,'Text','Theme');themeSelect=uidropdown(p,'Items',{'Light','Dark'},'ValueChangedFcn',@(~,e)theme(e.Value));
uilabel(p,'Text','Euler history');angles=uidropdown(p,'Items',{'Wrapped','Unwrapped'},'ValueChangedFcn',@(~,~)plotHistory());
uilabel(p,'Text','History');history=uidropdown(p,'Items',{'Velocity / Euler','Body rates / Euler rates','Transport terms','Fixed point','Angular acceleration'},'ValueChangedFcn',@(~,~)plotHistory());
uibutton(p,'Text','Tolerance study','ButtonPushedFcn',@study);uibutton(p,'Text','Help','ButtonPushedFcn',@help);
q=uigridlayout(g,[5 2]);q.Layout.Row=2;q.Layout.Column=2;q.RowHeight={32,'3x',68,58,'2x'};q.ColumnWidth={'3x','2x'};
bar=uigridlayout(q,[1 5]);bar.Layout.Column=[1 2];bar.Padding=[0 0 0 0];
ax=uiaxes(q);ax.Layout.Row=2;ax.Layout.Column=1;body=uiaxes(q);body.Layout.Row=2;body.Layout.Column=2;
for spec={'Rotate','Zoom','Pan','Top','Reset view'},name=spec{1};uibutton(bar,'Text',name,'ButtonPushedFcn',@(~,~)camera(name));end
cards=uigridlayout(q,[1 4]);cards.Layout.Row=3;cards.Layout.Column=[1 2];cards.Padding=[0 0 0 0];vals=gobjects(1,4);labels={'TIME (s)','POSITION A (m)','SPEED (m/s)','ACCEL (m/s^2)'};
for k=1:4,pp=uipanel(cards,'Title',labels{k});ll=uigridlayout(pp,[1 1]);ll.Padding=[4 2 4 2];vals(k)=uilabel(ll,'Text','--','FontWeight','bold','FontSize',16,'HorizontalAlignment','center');end
linebar=uigridlayout(q,[2 4]);linebar.Layout.Row=4;linebar.Layout.Column=[1 2];linebar.RowHeight={20,24};linebar.ColumnWidth={70,70,'1x',90};linebar.Padding=[0 0 0 0];
lab=uilabel(linebar,'Text','SIMULATION TIMELINE (s)','FontWeight','bold');lab.Layout.Column=[1 4];
uibutton(linebar,'Text','Play','ButtonPushedFcn',@play);uibutton(linebar,'Text','Stop','ButtonPushedFcn',@(~,~)stopPlay());slider=uislider(linebar,'Limits',[0 10],'MajorTicks',[],'ValueChangedFcn',@(~,e)seek(e.Value),'ValueChangingFcn',@(~,e)seek(e.Value));endLabel=uilabel(linebar,'Text','0 / 10 s');
av=uiaxes(q);av.Layout.Row=5;av.Layout.Column=1;ae=uiaxes(q);ae.Layout.Row=5;ae.Layout.Column=2;
status=uitextarea(g,'Editable','off','Value',{'Ready. Prescribed kinematics only; no forces or moments.'});status.Layout.Row=3;status.Layout.Column=[1 2];
s=[];F=[];B=[];marker=[];cursor1=[];cursor2=[];playing=false;busy=false;idx=1;dirty=false;
camera('Rotate');theme('Light');
 function markCustom(),scenario.Value='Custom';dirty=true;playing=false;status.Value={'Inputs changed. Run to update results.'};end
 function preset(name)
  if strcmp(name,'Custom'),return;end
  d=defaults;switch name
   case 'Straight',d{5}='0 0 0';
   case 'Circle',d{6}='24';
   case 'Helix',d{3}='20 0 -5';d{6}='48';
   case 'Combined',d{5}='10 5 15';
   case 'Accelerated',d{5}='0 0 0';d{4}='2 0 0';d{8}='0.5 0 0';
   case 'Variable yaw',d{5}='0 0 0';d{9}='0 0 3';
  end
  for ii=1:12,edits{ii}.Value=d{ii};end
  dirty=true;playing=false;status.Value={'Scenario changed. Run to update results.'};
 end
 function c=config()
  c=struct('euler',deg2rad(read(1,3)),'x0',read(2,3),'v0',read(3,3),'aB',read(4,3),'wB',deg2rad(read(5,3)),'duration',read(6,1),'dt',read(7,1),'jB',read(8,3),'alphaB',deg2rad(read(9,3)),'pointB',read(10,3),'relTol',read(11,1),'absTol',read(12,1));
 end
 function run(~,~)
  if busy||playing,return;end
  busy=true;dirty=true;
  try
   z=simulateKinematics(config());s=z;idx=1;slider.Value=0;slider.Limits=[0 s.t(end)];
   cla(ax,'reset');cla(body,'reset');F=loadF4Model([],ax);B=loadF4Model([],body);
   for M={F,B},delete(findobj(M{1}.Transform,'Type','line'));delete(findobj(M{1}.Transform,'Type','text'));end
   hold(ax,'on');plot3(ax,s.x(:,1),s.x(:,2),s.x(:,3),'LineWidth',2,'Color',[.15 .48 .8]);
   if norm(s.config.pointB)>0,plot3(ax,s.pointX(:,1),s.pointX(:,2),s.pointX(:,3),'--','Color',[.8 .45 .1],'LineWidth',1.5);end
   marker=plot3(ax,s.x(1,1),s.x(1,2),s.x(1,3),'o','MarkerSize',6,'MarkerFaceColor',[.15 .48 .8]);
   span=max(max(s.x,[],1)-min(s.x,[],1));radius=max(vecnorm(F.VerticesBody,2,2));F.Scale=max(span*.055,1)/radius;
   pad=max(span*.1,2);allX=[s.x;s.pointX];lo=min(allX,[],1)-pad;hi=max(allX,[],1)+pad;
   axis(ax,'equal');xlim(ax,[lo(1) hi(1)]);ylim(ax,[lo(2) hi(2)]);zlim(ax,[lo(3) hi(3)]);xlabel(ax,'X_A (m)');ylabel(ax,'Y_A (m)');zlabel(ax,'Z_A (m)');title(ax,'Trajectory in A | glyph not to scale');
   L=radius*1.15;axis(body,'equal');xlim(body,[-L L]);ylim(body,[-L L]);zlim(body,[-L L]);xlabel(body,'X_A');ylabel(body,'Y_A');zlabel(body,'Z_A');title(body,'Attitude | reference A');
   camera('Reset view');plotHistory();dirty=false;showSample(1);theme(themeSelect.Value);
  catch ME,dirty=true;status.Value={ME.message};end
  busy=false;
 end
 function v=read(k,n)
  v=str2double(regexp(strtrim(edits{k}.Value),'[\s,;]+','split'))';validateattributes(v,{'numeric'},{'real','finite','numel',n});
 end
 function camera(mode)
  try
   for a=[ax body]
    switch mode
     case 'Rotate',a.Interactions=[rotateInteraction zoomInteraction];
     case 'Zoom',a.Interactions=zoomInteraction;
     case 'Pan',a.Interactions=panInteraction;
     case 'Top',view(a,0,90);a.Interactions=[rotateInteraction zoomInteraction];
     case 'Reset view',view(a,35,25);a.CameraViewAngleMode='auto';a.CameraTargetMode='auto';a.Interactions=[rotateInteraction zoomInteraction];
    end
   end
  catch ME,status.Value={ME.message};end
 end
 function plotHistory()
  if isempty(s),return;end
  a=s.euler;if strcmp(angles.Value,'Unwrapped'),a=s.eulerContinuous;end
  switch history.Value
   case 'Velocity / Euler',draw(av,s.vA,'Velocity in A (m/s)',{'X','Y','Z'});draw(ae,rad2deg(a),['Euler angles (deg) - ' angles.Value],{'Yaw','Pitch','Roll'});
   case 'Body rates / Euler rates',draw(av,rad2deg(s.wB),'Body rates (deg/s)',{'p','q','r'});draw(ae,rad2deg(s.eulerRates),'Euler rates (deg/s)',{'Yaw','Pitch','Roll'});
   case 'Transport terms',draw(av,s.componentA,'R dv_B/dt (m/s^2)',{'X','Y','Z'});draw(ae,s.transportA,'R (omega cross v) (m/s^2)',{'X','Y','Z'});
   case 'Fixed point',draw(av,s.pointV,'Point velocity A (m/s)',{'X','Y','Z'});draw(ae,s.pointA,'Point acceleration A (m/s^2)',{'X','Y','Z'});
   case 'Angular acceleration',draw(av,rad2deg(s.wA),'Angular velocity A (deg/s)',{'X','Y','Z'});draw(ae,rad2deg(s.alphaA),'Angular acceleration A (deg/s^2)',{'X','Y','Z'});
  end
  cursor1=xline(av,s.t(idx),'--','HandleVisibility','off');cursor2=xline(ae,s.t(idx),'--','HandleVisibility','off');theme(themeSelect.Value);
 end
 function draw(a,y,ttl,leg)
  cla(a);hold(a,'off');a.ColorOrder=[.12 .48 .85;.85 .35 .12;.15 .65 .38];plot(a,s.t,y,'LineWidth',1.7);title(a,ttl);xlabel(a,'Time (s)');legend(a,leg,'Location','best');grid(a,'on');
 end
 function seek(t),if isempty(s)||busy||dirty,return;end;playing=false;[~,i]=min(abs(s.t-t));showSample(i);end
 function showSample(i)
  if isempty(s)||isempty(F)||~isvalid(g),return;end
  idx=max(1,min(numel(s.t),i));i=idx;R=s.T(:,:,i)';F.Transform.Matrix=[F.Scale*R s.x(i,:)';0 0 0 1];B.Transform.Matrix=[R zeros(3,1);0 0 0 1];set(marker,'XData',s.x(i,1),'YData',s.x(i,2),'ZData',s.x(i,3));slider.Value=s.t(i);endLabel.Text=sprintf('%.2f / %.2f',s.t(i),s.t(end));
  if isgraphics(cursor1),cursor1.Value=s.t(i);end;if isgraphics(cursor2),cursor2.Value=s.t(i);end
  vals(1).Text=sprintf('%.2f',s.t(i));vals(2).Text=sprintf('%.1f / %.1f / %.1f',s.x(i,:));vals(3).Text=sprintf('%.3f',norm(s.vA(i,:)));vals(4).Text=sprintf('%.3f',norm(s.aA(i,:)));
  status.Value={sprintf('Position A [%.3f %.3f %.3f] m | body rates [%.2f %.2f %.2f] deg/s',s.x(i,:),rad2deg(s.wB(i,:))),sprintf('DCM reference %.3e | transport residual %.3e | raw q norm error %.3e',max(s.referenceError),max(s.transportError),max(s.qNormError)),sprintf('Compute %.4f s | Euler singular sample %d | prescribed kinematics only',s.elapsed,s.locked(i))};
 end
 function play(~,~)
  if isempty(s)||playing||busy||dirty,return;end
  if idx==numel(s.t),showSample(1);end;playing=true;start=s.t(idx);clock=tic;
  while playing&&isvalid(g)
   i=find(s.t<=start+str2double(speed.Value)*toc(clock),1,'last');showSample(i);drawnow;if i==numel(s.t),break;end;pause(.02);
  end
  playing=false;
 end
 function stopPlay(),playing=false;end
 function export(~,~)
  if isempty(s)||dirty||busy,return;end;[n,d]=uiputfile('*.mat');if isequal(n,0),return;end;result=s;save(fullfile(d,n),'result');
 end
 function study(~,~)
  if busy||playing,return;end;busy=true;
  try,c=config();a=simulateKinematics(c);c.relTol=c.relTol/10;c.absTol=c.absTol/10;b=simulateKinematics(c);status.Value={sprintf('Tolerance refinement: max position difference %.3e m',max(vecnorm(a.x-b.x,2,2))),sprintf('Max DCM difference %.3e (Frobenius)',max(arrayfun(@(i)norm(a.T(:,:,i)-b.T(:,:,i),'fro'),1:numel(a.t)))),sprintf('Runtime %.4f / %.4f s | comparison, not certified error bound',a.elapsed,b.elapsed)};catch ME,status.Value={ME.message};end;busy=false;
 end
 function help(~,~)
  status.Value={'A inertial; B body; 3-2-1 Euler. Component rate is not physical acceleration.','Fixed point offset is constant in B, measured from model reference (not verified CG).','Timeline in seconds. Camera changes view only. Unwrapped Euler is componentwise; singular rates are NaN.'};
 end
 function theme(mode)
  if strcmp(mode,'Dark'),bg=[.09 .13 .19];panel=[.14 .19 .26];fg=[.9 .93 .98];else,bg=[.95 .96 .98];panel=[1 1 1];fg=[.12 .18 .25];end
  objs=findall(g);for j=1:numel(objs),o=objs(j);if isa(o,'matlab.ui.container.GridLayout'),o.BackgroundColor=bg;elseif isa(o,'matlab.ui.control.Label')||isa(o,'matlab.ui.control.Slider'),o.FontColor=fg;elseif isa(o,'matlab.ui.container.Panel'),o.BackgroundColor=panel;o.ForegroundColor=fg;elseif isprop(o,'FontColor')&&isprop(o,'BackgroundColor'),o.FontColor=fg;o.BackgroundColor=panel;end;end
  for a=[ax body av ae],a.Color=panel;a.XColor=fg;a.YColor=fg;a.ZColor=fg;a.Title.Color=fg;a.GridColor=fg;end
  for a=[av ae],if ~isempty(a.Legend)&&isvalid(a.Legend),a.Legend.Color=panel;a.Legend.TextColor=fg;end;end
 end
end
