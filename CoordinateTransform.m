function [T_target_source, route] = CoordinateTransform(source, target, params, referenceSystem)
%COORDINATETRANSFORM Build a transformation between any supported Zipfel Ch.3 systems.
%   [T,route] = CoordinateTransform(source,target,params,'G')
%   [T,route] = CoordinateTransform(source,target,params,'L')
%
%   Core convention: v_target = T_target_source * v_source.
%   Angles are in RADIANS. Missing angular parameters default to zero, except
%   longitude0/latitude0, which must be supplied when a route crosses E <-> L.
%
%   Supported systems:
%     H heliocentric, I inertial, E Earth, G geographic, L fixed local-level,
%     B body, S stability, W aircraft wind, R missile aeroballistic, A
%     missile aeroballistic-wind, V flight-path.
%
%   G and L are alternative navigation references for the B/V branch:
%     referenceSystem='G': B and V are attached to geographic coordinates.
%     referenceSystem='L': B and V are attached to the fixed local-level axes.

if nargin < 3 || isempty(params), params = struct(); end
if nargin < 4 || isempty(referenceSystem), referenceSystem = 'G'; end
if ~isstruct(params) || ~isscalar(params)
    error('CoordinateTransform:BadParams','params must be a scalar struct.');
end

referenceSystem = upper(char(referenceSystem));
if ~any(strcmp(referenceSystem, {'G','L'}))
    error('CoordinateTransform:BadReference', 'referenceSystem must be ''G'' or ''L''.');
end
source = upper(char(source)); target = upper(char(target));
parent = struct('H','','I','H','E','I','G','E','L','E', ...
                'B',referenceSystem,'S','B','W','S','R','B','A','R', ...
                'V',referenceSystem);

route = localRoute(source, target, parent);
T_target_source = eye(3);
for k = 1:numel(route)-1
    a = route{k}; b = route{k+1};
    if strcmp(parent.(b), a)
        step = localEdge(b, a, params);
    elseif strcmp(parent.(a), b)
        step = localEdge(a, b, params);
        step = step.';
    else
        error('CoordinateTransform:InvalidRoute','Invalid frame-graph edge.');
    end
    T_target_source = step * T_target_source;
end
end

function T = localEdge(child, parentFrame, p)
switch child
    case 'I'
        T = TM_IH(getAngle(p,'epsilon',0));
    case 'E'
        T = TM_EI(getAngle(p,'xi',0));
    case 'G'
        T = TM_GE(getAngle(p,'longitude',0), getAngle(p,'latitude',0));
    case 'L'
        lon0 = getAngle(p,'longitude0',NaN);
        lat0 = getAngle(p,'latitude0',NaN);
        if ~isfinite(lon0) || ~isfinite(lat0)
            error('CoordinateTransform:MissingLocalLevelAnchor', ...
                'Supply params.longitude0 and params.latitude0 (radians) for a route through L.');
        end
        T = TM_LE(lon0, lat0);
    case 'B'
        if strcmp(parentFrame,'G')
            T = TM_BG(getAngle(p,'yaw',0), getAngle(p,'pitch',0), getAngle(p,'roll',0));
        elseif strcmp(parentFrame,'L')
            T = TM_BL(getAngle(p,'yaw',0), getAngle(p,'pitch',0), getAngle(p,'roll',0));
        else
            error('CoordinateTransform:BadBodyParent','B must be attached to G or L.');
        end
    case 'S'
        T = TM_SB(getAngle(p,'alpha',0));
    case 'W'
        T = TM_WS(getAngle(p,'beta',0));
    case 'R'
        T = TM_RB(getAngle(p,'aero_roll',0));
    case 'A'
        T = TM_AR(getAngle(p,'alpha_total',0));
    case 'V'
        if strcmp(parentFrame,'G')
            T = TM_VG(getAngle(p,'heading',0), getAngle(p,'flight_path',0));
        elseif strcmp(parentFrame,'L')
            T = TM_VL(getAngle(p,'heading',0), getAngle(p,'flight_path',0));
        else
            error('CoordinateTransform:BadVelocityParent','V must be attached to G or L.');
        end
    otherwise
        error('CoordinateTransform:UnknownFrame','Unknown child frame: %s', child);
end
end

function value = getAngle(params, name, defaultValue)
if isfield(params, name)
    value = params.(name);
else
    value = defaultValue;
end
if ~isnumeric(value) || ~isreal(value) || ~isscalar(value) || ~isfinite(value)
    error('CoordinateTransform:BadAngle','Parameter %s must be a finite real scalar (radians).',name);
end
end

function route = localRoute(source, target, parent)
known = fieldnames(parent);
if ~any(strcmp(source, known)) || ~any(strcmp(target, known))
    error('CoordinateTransform:UnknownFrame','Unknown source/target: %s -> %s.',source,target);
end
sChain = localChain(source,parent); tChain = localChain(target,parent);
common = '';
for k = 1:numel(sChain)
    if any(strcmp(tChain,sChain{k}))
        common = sChain{k}; break;
    end
end
if isempty(common)
    error('CoordinateTransform:DisconnectedFrames','No route between %s and %s.',source,target);
end
si = find(strcmp(sChain,common),1); ti = find(strcmp(tChain,common),1);
route = [sChain(1:si), fliplr(tChain(1:ti-1))];
end

function chain = localChain(frame,parent)
chain = {frame};
while ~isempty(parent.(frame))
    frame = parent.(frame);
    chain{end+1} = frame; %#ok<AGROW>
end
end
