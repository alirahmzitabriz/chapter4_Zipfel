function testGUISmoke
% Run in desktop MATLAB. Does not test mouse gestures or modal export.
t=tic;main;f=findall(groot,'Type','figure','Name','Aerospace Dynamics v8 | Modeling & Simulation');assert(~isempty(f));f=f(1);cleanup=onCleanup(@()delete(f));
tabs=findall(f,'Type','uitabgroup');tabs=tabs(1);
for k=1:numel(tabs.Children),if strcmp(tabs.Children(k).Title,'4.2 Kinematics'),tabs.SelectedTab=tabs.Children(k);break;end;end
cb=tabs.SelectionChangedFcn;cb(tabs,[]);drawnow;tab=tabs.SelectedTab;
for name={'Rotate','Zoom','Pan','Top','Reset view','Run'}
 b=findall(tab,'Type','uibutton','Text',name{1});assert(~isempty(b),['Missing ' name{1}]);cb=b(1).ButtonPushedFcn;cb(b(1),[]);drawnow;
end
areas=findall(tab,'Type','uitextarea');assert(~isempty(areas));assert(any(contains(string(areas(1).Value),'Compute')),'Run did not reach sample display');
for name={'Rotate','Zoom','Pan','Top','Reset view'},b=findall(tab,'Type','uibutton','Text',name{1});cb=b(1).ButtonPushedFcn;cb(b(1),[]);end
fprintf('GUI smoke test passed in %.4f s\n',toc(t));
end
