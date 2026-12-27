function rotationTensorApp
% V4: native MATLAB dashboard; computational core unchanged.
f=uifigure('Name','Aerospace Dynamics v8 | Modeling & Simulation','Position',[40 40 1250 780]);
shell=uigridlayout(f,[1 1]); shell.Padding=[0 0 0 0]; tabs=uitabgroup(shell); t1=uitab(tabs,'Title','4.1 Rotation Tensor'); t2=uitab(tabs,'Title','4.2 Kinematics'); t3=uitab(tabs,'Title','4.3 Attitude');
outer=uigridlayout(t1,[4 1]); outer.RowHeight={42,34,'1x',24}; outer.Padding=[12 8 12 8];
header=uigridlayout(outer,[1 4]); header.ColumnWidth={'1x',100,90,90};
uilabel(header,'Text','AEROSPACE DYNAMICS  /  Modeling & Simulation','FontWeight','bold','FontSize',19);
uidropdown(header,'Items',{'Light','Dark'},'ValueChangedFcn',@(~,e)safeTheme(e.Value));
uibutton(header,'Text','Export','ButtonPushedFcn',@exportState); uibutton(header,'Text','Help','ButtonPushedFcn',@showHelp);
nav=uigridlayout(outer,[1 4]); nav.Padding=[0 0 0 0];
uibutton(nav,'Text','4.1  Rotation Tensor','FontWeight','bold');
uibutton(nav,'Text','4.2  Kinematics','ButtonPushedFcn',@(~,~)selectKinematics()); uibutton(nav,'Text','4.3  Attitude','ButtonPushedFcn',@(~,~)selectAttitude()); uibutton(nav,'Text','Simulation (planned)','Enable','off');
g=uigridlayout(outer,[1 2]); g.ColumnWidth={'2x','1x'}; g.Padding=[0 0 0 0];
uilabel(outer,'Text','Zipfel Ch. 4.1  |  Right-handed frames  |  STL units unverified  |  Kinematics only');
current=eye(3); unit='deg';
c=uigridlayout(g,[4 1]); c.RowHeight={64,'1x',108,22}; c.Padding=[0 0 0 0];
bar=uigridlayout(c,[2 5]); bar.Padding=[0 0 0 0];
ax=uiaxes(c); ax.Layout.Row=2;
for spec={'Rotate','Zoom','Pan','Reset view','Top','Bottom','Front','Side','Fit','Expand'}
    name=spec{1}; uibutton(bar,'Text',name,'ButtonPushedFcn',@(~,~)viewAction(name));
end
cards=uigridlayout(c,[1 3]); cards.Padding=[0 0 0 0];
[rollLabel,rollEdit,roll]=angleCard(cards,'ROLL',180);
[pitchLabel,pitchEdit,pitch]=angleCard(cards,'PITCH',90);
[yawLabel,yawEdit,yaw]=angleCard(cards,'YAW',180);
uilabel(c,'Text','Solid: body B  |  Dashed: reference A  |  Purple: rotation axis','HorizontalAlignment','center');
r=uigridlayout(g,[5 1]); r.RowHeight={148,148,150,155,60}; r.Scrollable='on'; r.Padding=[0 0 0 0];
[passivePanel,passiveCells]=matrixCard(r,'PASSIVE DCM   T_BA');
[activePanel,activeCells]=matrixCard(r,'ACTIVE ROTATION   R = T_BA transpose');
inputs=uipanel(r,'Title','ATTITUDE INPUT / REPRESENTATIONS','FontWeight','bold');
l=uigridlayout(inputs,[4 2]); l.RowHeight={25,25,25,25}; l.ColumnWidth={'1x','1x'}; l.Padding=[5 3 5 3];
qe=uieditfield(l,'text','Value','1 0 0 0','Tooltip','Quaternion [q0 q1 q2 q3]'); uibutton(l,'Text','Apply quaternion','ButtonPushedFcn',@fromQ);
ne=uieditfield(l,'text','Value','1 0 0','Tooltip','Axis [nx ny nz]'); ae=uieditfield(l,'numeric','Value',0,'Tooltip','Axis angle');
uibutton(l,'Text','Apply axis-angle','ButtonPushedFcn',@fromAxis); uibutton(l,'Text','Edit / apply DCM','ButtonPushedFcn',@fromMatrix);
units=uidropdown(l,'Items',{'deg','rad'},'ValueChangedFcn',@(~,e)changeUnits(e.Value)); uibutton(l,'Text','Reset attitude','ButtonPushedFcn',@(~,~)update(eye(3)));
validation=uipanel(r,'Title','NUMERICAL VALIDATION','FontWeight','bold'); vg=uigridlayout(validation,[1 1]); vg.Padding=[4 4 4 4]; diag=uitextarea(vg,'Editable','off','FontSize',12);
status=uitextarea(r,'Editable','off','Value',{'Ready'});
F=loadF4Model([],ax); delete(findobj(F.Transform,'Type','line')); delete(findobj(F.Transform,'Type','text'));
L=1.05*max(vecnorm(F.VerticesBody,2,2)); colors=[.85 .15 .15;.1 .6 .2;.15 .35 .9]; hold(ax,'on');
for j=1:3
    v=zeros(1,3); v(j)=L;
    line('Parent',F.Transform,'XData',[0 v(1)],'YData',[0 v(2)],'ZData',[0 v(3)],'Color',colors(j,:),'LineWidth',2.5);
    text('Parent',F.Transform,'Position',v,'String',sprintf('%c_B','X'+j-1),'Color',colors(j,:),'FontWeight','bold');
    line(ax,[0 v(1)],[0 v(2)],[0 v(3)],'Color',colors(j,:),'LineStyle','--','LineWidth',1.2);
    text(ax,v(1),v(2),v(3),sprintf('%c_A','X'+j-1),'Color',colors(j,:));
end
axisLine=line(ax,[0 0],[0 0],[0 0],'Color',[.6 .1 .7],'LineWidth',2,'LineStyle',':');
view(ax,35,25); axis(ax,'equal'); xlim(ax,[-L L]*1.08); ylim(ax,[-L L]*1.08); zlim(ax,[-L L]*1.08);
xlabel(ax,'X_A'); ylabel(ax,'Y_A'); zlabel(ax,'Z_A'); title(ax,'Reference A / Body B');
camzoom(ax,1.65);
drawnow;
initialCamera={ax.CameraPosition,ax.CameraTarget,ax.CameraUpVector,ax.CameraViewAngle};
F.Patch.FaceColor=[.65 .70 .76];
cameraMode('rotate');
roll.ValueChangingFcn=@(~,e)fromEuler(1,e.Value); pitch.ValueChangingFcn=@(~,e)fromEuler(2,e.Value); yaw.ValueChangingFcn=@(~,e)fromEuler(3,e.Value);
roll.ValueChangedFcn=@(~,~)fromEuler(0,0); pitch.ValueChangedFcn=roll.ValueChangedFcn; yaw.ValueChangedFcn=roll.ValueChangedFcn;
rollEdit.ValueChangedFcn=@(~,~)fromNumeric(); pitchEdit.ValueChangedFcn=rollEdit.ValueChangedFcn; yawEdit.ValueChangedFcn=rollEdit.ValueChangedFcn;
tabs.SelectionChangedFcn=@openKinematics;
update(eye(3)); try, theme('Light'); catch ME, status.Value={ME.message}; end
    function selectKinematics()
        tabs.SelectedTab=t2; openKinematics([],[]);
    end
    function selectAttitude()
        tabs.SelectedTab=t3; openKinematics([],[]);
    end
    function openKinematics(~,~)
        if tabs.SelectedTab==t2 && isempty(t2.Children), kinematicsApp(t2); end
        if tabs.SelectedTab==t3 && isempty(t3.Children), attitudeApp(t3); end
    end
    function [label,edit,slider]=angleCard(parent,name,bound)
        panel=uipanel(parent,'BorderType','line'); layout=uigridlayout(panel,[3 1]); layout.RowHeight={20,36,22}; layout.Padding=[8 3 8 3];
        label=uilabel(layout,'Text',[name ' (deg)'],'FontWeight','bold');
        edit=uieditfield(layout,'numeric','Limits',[-bound bound],'Value',0,'FontSize',22,'ValueDisplayFormat','%.2f');
        slider=uislider(layout,'Limits',[-bound bound],'MajorTicks',[-bound 0 bound]);
    end
    function [panel,cells]=matrixCard(parent,name)
        panel=uipanel(parent,'Title',name,'FontWeight','bold'); layout=uigridlayout(panel,[3 5]); layout.ColumnWidth={12,'1x','1x','1x',12}; layout.Padding=[6 4 6 4];
        cells=cell(3,3);
        for ii=1:3
            left=uilabel(layout,'Text',char(9121+ii-1),'FontSize',24,'HorizontalAlignment','center'); left.Layout.Row=ii; left.Layout.Column=1;
            right=uilabel(layout,'Text',char(9124+ii-1),'FontSize',24,'HorizontalAlignment','center'); right.Layout.Row=ii; right.Layout.Column=5;
            for jj=1:3
                h=uilabel(layout,'Text','0.00000','FontName','Consolas','FontSize',14,'HorizontalAlignment','center'); h.Layout.Row=ii; h.Layout.Column=jj+1; cells{ii,jj}=h;
            end
        end
    end
    function viewAction(name)
        switch name
            case 'Rotate', cameraMode('rotate');
            case 'Zoom', cameraMode('zoom');
            case 'Pan', cameraMode('pan');
            case 'Reset view', resetView();
            case 'Top', topView();
            case 'Bottom', bottomView();
            case 'Front', view(ax,90,0); cameraMode('rotate');
            case 'Side', view(ax,0,0); cameraMode('rotate');
            case 'Fit', resetView();
            case 'Expand', expandView();
        end
    end
    function cameraMode(mode)
        % UIAxes interactions affect only the camera, never the attitude.
        try
            switch mode
                case 'rotate'
                    ax.Interactions = [rotateInteraction zoomInteraction];

                case 'zoom'
                    
                    ax.Interactions=zoomInteraction;
                case 'pan'
                    
                    ax.Interactions=panInteraction;
            end
        catch ME
            status.Value={ME.message};
        end
    end
    function resetView()
        ax.CameraPosition=initialCamera{1};
        ax.CameraTarget=initialCamera{2};
        ax.CameraUpVector=initialCamera{3};
        ax.CameraViewAngle=initialCamera{4};
        cameraMode('rotate');
    end
    function topView()
        F.ResetTopView();
        cameraMode('rotate');
    end
    function fromEuler(k,v)
        a=[roll.Value pitch.Value yaw.Value]; if k>0, a(k)=v; end
        rollEdit.Value=a(1); pitchEdit.Value=a(2); yawEdit.Value=a(3); applyEuler(a,false);
    end
    function fromQ(~,~)
        try q=parse(qe.Value,4); if norm(q)<1e-12, error('Zero quaternion.'); end; update(rotationTensorFromQuaternion(q/norm(q))'); catch ME, status.Value={ME.message}; end
    end
    function fromAxis(~,~)
        try n=parse(ne.Value,3); if norm(n)<1e-12, error('Zero axis.'); end; update(rotationTensorFromAxisAngle(n/norm(n),toRad(ae.Value))'); catch ME, status.Value={ME.message}; end
    end
    function fromMatrix(~,~)
        try
            prompts=arrayfun(@(k)sprintf('T(%d,%d)',mod(k-1,3)+1,ceil(k/3)),1:9,'UniformOutput',false);
            defaults=arrayfun(@(x)sprintf('%.16g',x),current(:),'UniformOutput',false);
            answer=inputdlg(prompts,'Edit passive DCM',1,defaults); if isempty(answer), return; end
            update(reshape(str2double(answer),3,3));
        catch ME, status.Value={ME.message}; end
    end
    function a=toRad(a)
        if strcmp(unit,'deg'), a=deg2rad(a); end
    end
    function a=fromRad(a)
        if strcmp(unit,'deg'), a=rad2deg(a); end
    end
    function applyEuler(a,sync)
        a=toRad(a); update(TM_BG(a(3),a(2),a(1)),sync);
    end
    function fromNumeric()
        applyEuler([rollEdit.Value pitchEdit.Value yawEdit.Value],true);
    end
    function changeUnits(value)
        unit=value; sliders=[roll pitch yaw]; edits=[rollEdit pitchEdit yawEdit]; labels=[rollLabel pitchLabel yawLabel]; names={'ROLL','PITCH','YAW'}; bounds=[180 90 180];
        if strcmp(unit,'rad'), bounds=deg2rad(bounds); end
        for k=1:3
            sliders(k).Value=0; edits(k).Value=0;
            sliders(k).Limits=[-bounds(k) bounds(k)]; sliders(k).MajorTicks=[-bounds(k) 0 bounds(k)]; edits(k).Limits=sliders(k).Limits;
            labels(k).Text=sprintf('%s (%s)',names{k},unit);
        end
        ae.Tooltip=['Axis angle (' unit ')']; update(current);
    end
    function bottomView()
        topView(); ax.CameraPosition=2*ax.CameraTarget-ax.CameraPosition;
    end
    function expandView()
        if isequal(g.ColumnWidth{2},0), g.ColumnWidth={'2x','1x'}; else, g.ColumnWidth={'1x',0}; end
    end
    function safeTheme(value)
        try, theme(value); catch ME, status.Value={ME.message}; end
    end
    function theme(value)
        dark=strcmp(value,'Dark');
        if dark, bg=[.09 .13 .19]; panel=[.14 .19 .26]; fg=[.89 .93 .98]; else, bg=[.95 .96 .98]; panel=[1 1 1]; fg=[.12 .18 .25]; end
        f.Color=bg;
        objs=findall(t1);
        for k=1:numel(objs)
            h=objs(k);
            if isa(h,'matlab.ui.container.GridLayout'), h.BackgroundColor=bg;
            elseif isa(h,'matlab.ui.container.Panel'), h.BackgroundColor=panel; h.ForegroundColor=fg;
            elseif isa(h,'matlab.ui.control.Label'), h.FontColor=fg;
            elseif isa(h,'matlab.ui.control.Button') || isa(h,'matlab.ui.control.EditField') || isa(h,'matlab.ui.control.NumericEditField') || isa(h,'matlab.ui.control.TextArea') || isa(h,'matlab.ui.control.DropDown'), h.BackgroundColor=panel; h.FontColor=fg;
            elseif isa(h,'matlab.ui.control.Table'), h.BackgroundColor=[panel; .95*panel]; h.FontColor=fg;
            elseif isa(h,'matlab.ui.control.Slider'), h.FontColor=fg;
            end
        end
        ax.Color=panel; ax.XColor=fg; ax.YColor=fg; ax.ZColor=fg; ax.GridColor=fg; ax.Title.Color=fg;
    end
    function exportState(~,~)
        [name,folder]=uiputfile({'*.mat','MAT state';'*.csv','CSV matrix'},'Export rotation'); if isequal(name,0), return; end
        try
            state=rotationRepresentations(current); file=fullfile(folder,name); [~,~,ext]=fileparts(file);
            if strcmpi(ext,'.csv'), writematrix(state.T,file); else, save(file,'state'); end
            status.Value={'Export complete',file};
        catch ME, status.Value={ME.message}; end
    end
    function showHelp(~,~)
        uialert(f,{'T_BA maps reference A components into body B. R=T_BA transpose rotates geometry in A.','Euler sequence: yaw-pitch-roll (3-2-1). Quaternion scalar first; active rotation.','Axis-angle is expressed in A. Camera controls do not change attitude.','STL origin is bounding-box center, not verified CG. STL units unverified.','Reference: Zipfel (2014), 3rd ed., Ch. 4.1, pp. 97-114.'},'Conventions and reference','Icon','info');
    end
    function update(T,sync)
        if nargin<2, sync=true; end
        t=tic; s=rotationRepresentations(T); current=s.T;
        F.Transform.Matrix=[s.R zeros(3,1);0 0 0 1];
        n=s.axis*L; if ~s.axisDefined, n=zeros(3,1); end
        set(axisLine,'XData',[-n(1) n(1)],'YData',[-n(2) n(2)],'ZData',[-n(3) n(3)]);
        a=fromRad(s.euler); if sync, yaw.Value=a(1); pitch.Value=a(2); roll.Value=a(3); end
        if sync, yawEdit.Value=a(1); pitchEdit.Value=a(2); rollEdit.Value=a(3); end
        for ii=1:3, for jj=1:3, passiveCells{ii,jj}.Text=sprintf('%.5f',s.T(ii,jj)); activeCells{ii,jj}.Text=sprintf('%.5f',s.R(ii,jj)); end, end; qe.Value=strtrim(sprintf('%.16g ',s.q)); ne.Value=strtrim(sprintf('%.16g ',s.axis)); ae.Value=fromRad(s.angle);

        msg='Regular Euler representation'; if s.locked, msg='Gimbal lock: roll set to zero for display'; end
        if ~s.axisDefined, msg=[msg '; identity: axis arbitrary']; end
        diag.Value={sprintf('det(T) = %.12f',s.determinant),sprintf('Orthogonality error = %.3e',s.orthError),sprintf('Quaternion reconstruction = %.3e',norm(rotationTensorFromQuaternion(s.q)-s.R,'fro')),sprintf('Quaternion norm = %.12f',norm(s.q)),sprintf('Axis angle: %.5f %s',ae.Value,unit),sprintf('Update computation: %.4f s',toc(t)),msg};
        status.Value={'Valid rotation',msg}; drawnow limitrate;
    end
end
function x=parse(str,n)
p=regexp(strtrim(str),'[\s,;]+','split'); x=str2double(p(:)); validateattributes(x,{'numeric'},{'real','finite','numel',n});
end
