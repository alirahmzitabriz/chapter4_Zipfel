function required = RequiredTransformAngles(source, target, referenceSystem)
%REQUIREDTRANSFORMANGLES List parameter fields used by CoordinateTransform.
%   required = RequiredTransformAngles(source,target,'G'|'L').
%   Angles are in radians. Local-level anchor longitude0/latitude0 are only
%   needed when the requested route actually crosses E <-> L.

if nargin < 3 || isempty(referenceSystem)
    referenceSystem = 'G';
end
[parent, ref] = localParents(referenceSystem);
route = localRoute(source, target, parent);
required = {};
for k = 1:numel(route)-1
    a = route{k}; b = route{k+1};
    if strcmp(parent.(b), a)
        child = b;
        childParent = a;
    elseif strcmp(parent.(a), b)
        child = a;
        childParent = b;
    else
        error('RequiredTransformAngles:InvalidRoute', 'Invalid frame-graph edge.');
    end
    switch child
        case 'I', fields = {'epsilon'};
        case 'E', fields = {'xi'};
        case 'G', fields = {'longitude','latitude'};
        case 'L', fields = {'longitude0','latitude0'};
        case 'B'
            if strcmp(childParent,'G') || strcmp(childParent,'L')
                fields = {'yaw','pitch','roll'};
            else
                error('RequiredTransformAngles:InvalidParent','Unexpected parent for B.');
            end
        case 'S', fields = {'alpha'};
        case 'W', fields = {'beta'};
        case 'R', fields = {'aero_roll'};
        case 'A', fields = {'alpha_total'};
        case 'V', fields = {'heading','flight_path'};
        otherwise, fields = {};
    end
    for j = 1:numel(fields)
        if ~any(strcmp(required, fields{j}))
            required{end+1} = fields{j}; %#ok<AGROW>
        end
    end
end
end

function [parent, ref] = localParents(referenceSystem)
ref = upper(char(referenceSystem));
if ~any(strcmp(ref, {'G','L'}))
    error('RequiredTransformAngles:BadReference', 'referenceSystem must be ''G'' or ''L''.');
end
parent = struct('H','','I','H','E','I','G','E','L','E', ...
                'B',ref,'S','B','W','S','R','B','A','R','V',ref);
end

function route = localRoute(source, target, parent)
source = upper(char(source)); target = upper(char(target));
known = fieldnames(parent);
if ~any(strcmp(source, known)) || ~any(strcmp(target, known))
    error('RequiredTransformAngles:UnknownFrame', 'Unknown source or target frame.');
end
sChain = localChain(source, parent);
tChain = localChain(target, parent);
common = '';
for k = 1:numel(sChain)
    if any(strcmp(tChain, sChain{k}))
        common = sChain{k}; break;
    end
end
if isempty(common)
    error('RequiredTransformAngles:DisconnectedFrames', 'No route between requested frames.');
end
si = find(strcmp(sChain, common),1);
ti = find(strcmp(tChain, common),1);
route = [sChain(1:si), fliplr(tChain(1:ti-1))];
end

function chain = localChain(frame, parent)
chain = {frame};
while ~isempty(parent.(frame))
    frame = parent.(frame);
    chain{end+1} = frame; %#ok<AGROW>
end
end
