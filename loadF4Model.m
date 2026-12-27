function F4 = loadF4Model(stlFile, ax, originSTL)
%LOADF4MODEL Load and display an F-4 Phantom II STL in the aircraft body frame.
%
%   F4 = loadF4Model()
%   F4 = loadF4Model(stlFile)
%   F4 = loadF4Model(stlFile, ax)
%   F4 = loadF4Model(stlFile, ax, originSTL)
%
% BODY-AXIS CONVENTION USED IN THIS PROJECT:
%   +X_B : forward, toward the nose
%   +Y_B : toward the aircraft's RIGHT wing (pilot's right)
%   +Z_B : downward, normal to the aircraft reference plane
%
% STL ORIENTATION FOUND IN THE SUPPLIED FILE:
%   +Y_STL : from nose toward tail
%   +X_STL : spanwise direction
%   +Z_STL : upward
%   When the aircraft is viewed from above with its nose pointing upward on
%   the screen, its right wing lies toward -X_STL.
%
% STL-TO-BODY TRANSFORMATION (right-handed, det = +1):
%   X_B = -(Y_STL - Y0_STL)
%   Y_B = -(X_STL - X0_STL)
%   Z_B = -(Z_STL - Z0_STL)
%
% CAMERA CONVENTION FOR THE DEFAULT TOP VIEW:
%   The camera is placed on the -Z_B side (above the aircraft), looking
%   toward +Z_B. Camera-up is +X_B. Consequently +X_B appears upward on
%   screen and +Y_B appears to the right on screen. +Z_B points into the
%   page, i.e. downward into the aircraft.
%
% IMPORTANT:
%   If originSTL is omitted, the bounding-box center is used as a temporary
%   reference origin. This is NOT a verified aircraft center of gravity.
%
%   The function uses MATLAB's stlread function (MATLAB R2018b or newer).
%
% OUTPUT STRUCTURE FIELDS:
%   Figure, Axes, Transform, Patch, Faces, VerticesBody, OriginSTL,
%   STLToBodyRotation, BoundingBoxBody, STLFile, ResetTopView.

    %% 1. Input handling
    if nargin < 1 || isempty(stlFile)
        stlFile = fullfile(fileparts(mfilename('fullpath')), 'F-4+Phantom+II.stl');
    end

    if isstring(stlFile)
        stlFile = char(stlFile);
    end

    if ~ischar(stlFile) || ~isfile(stlFile)
        error('loadF4Model:FileNotFound', ...
            ['STL file not found. Put the STL in the Current Folder, ', ...
             'or pass its full file path.']);
    end

    if nargin < 2
        ax = [];
    end

    if nargin < 3
        originSTL = [];
    end

    %% 2. Read STL geometry
    if exist('stlread', 'file') == 0 && exist('stlread', 'builtin') == 0
        error('loadF4Model:STLReadUnavailable', ...
            ['MATLAB could not find stlread. The built-in stlread is ', ...
             'available in MATLAB R2018b and newer.']);
    end

    try
        TR = stlread(stlFile);
    catch ME
        error('loadF4Model:STLReadFailed', ...
            'Could not read the STL file "%s". MATLAB reported: %s', ...
            stlFile, ME.message);
    end

    if isa(TR, 'triangulation')
        verticesSTL = double(TR.Points);
        faces = double(TR.ConnectivityList);
    else
        error('loadF4Model:UnexpectedSTLFormat', ...
            ['stlread did not return a triangulation object. ', ...
             'Check the MATLAB version and stlread implementation.']);
    end

    if isempty(verticesSTL) || isempty(faces) || size(verticesSTL,2) ~= 3
        error('loadF4Model:EmptySTL', ...
            'The STL file does not contain usable 3-D triangle geometry.');
    end

    if any(~isfinite(verticesSTL(:))) || any(~isfinite(faces(:)))
        error('loadF4Model:InvalidSTLData', ...
            'The STL file contains non-finite vertex or face values.');
    end

    %% 3. Define a temporary reference origin in the ORIGINAL STL frame
    if isempty(originSTL)
        minSTL = min(verticesSTL, [], 1);
        maxSTL = max(verticesSTL, [], 1);
        originSTL = 0.5 * (minSTL + maxSTL);
    end

    validateattributes(originSTL, {'numeric'}, ...
        {'real', 'finite', 'vector', 'numel', 3}, ...
        mfilename, 'originSTL');
    originSTL = reshape(double(originSTL), 1, 3);

    %% 4. Convert STL coordinates to the requested body coordinates
    % Rows of R_B_STL map STL coordinates into body coordinates.
    % det(R_B_STL) = +1, so this is a proper rotation, not a reflection.
    R_B_STL = [ 0 -1  0; ...
               -1  0  0; ...
                0  0 -1];

    verticesSTLCentered = verticesSTL - originSTL;
    verticesBody = (R_B_STL * verticesSTLCentered.').';

    %% 5. Create or validate the axes
    createdFigure = isempty(ax);

    if createdFigure
        fig = figure( ...
            'Name', 'F-4 Phantom II | Aircraft Body Coordinate System', ...
            'Color', 'w', ...
            'NumberTitle', 'off', ...
            'Position', [100 100 1100 780]);
        ax = axes('Parent', fig, 'Position', [0.08 0.09 0.86 0.83]);
    else
        if ~isscalar(ax) || ~isgraphics(ax) || ...
                ~(isprop(ax, 'XLim') && isprop(ax, 'YLim') && isprop(ax, 'ZLim'))
            error('loadF4Model:InvalidAxes', ...
                'The second input must be one valid Cartesian axes or UIAxes handle.');
        end
        fig = ancestor(ax, 'figure');
        cla(ax);
    end

    %% 6. Create a transform parent for future aircraft attitude changes
    % The STL geometry is created only once. Later attitude changes can be
    % applied by changing F4.Transform.Matrix.
    transformHandle = hgtransform('Parent', ax);

    aircraftPatch = patch( ...
        'Parent', transformHandle, ...
        'Faces', faces, ...
        'Vertices', verticesBody, ...
        'FaceColor', [0.68 0.72 0.78], ...
        'EdgeColor', 'none', ...
        'FaceAlpha', 1, ...
        'FaceLighting', 'gouraud', ...
        'AmbientStrength', 0.38, ...
        'DiffuseStrength', 0.72, ...
        'SpecularStrength', 0.20, ...
        'SpecularExponent', 20);

    %% 7. Add a visible body-axis reference marker
    % The X/Y marker is placed just above the top surface so that the model
    % does not hide it in the default top view. It is a visual direction
    % marker; the actual transformation origin remains [0 0 0].
    bodyMin = min(verticesBody, [], 1);
    bodyMax = max(verticesBody, [], 1);
    bodyExtent = max(bodyMax - bodyMin);
    axisLength = 0.18 * bodyExtent;
    markerZ = bodyMin(3) - 0.025 * bodyExtent;

    xAxisLine = line( ...
        'Parent', transformHandle, ...
        'XData', [0 axisLength], ...
        'YData', [0 0], ...
        'ZData', [markerZ markerZ], ...
        'Color', [0.85 0.12 0.12], ...
        'LineWidth', 2.5);

    yAxisLine = line( ...
        'Parent', transformHandle, ...
        'XData', [0 0], ...
        'YData', [0 axisLength], ...
        'ZData', [markerZ markerZ], ...
        'Color', [0.10 0.55 0.20], ...
        'LineWidth', 2.5);

    xAxisLabel = text( ...
        'Parent', transformHandle, ...
        'Position', [axisLength 0 markerZ], ...
        'String', '+X Forward', ...
        'Color', [0.75 0.08 0.08], ...
        'FontWeight', 'bold', ...
        'FontSize', 9, ...
        'VerticalAlignment', 'bottom');

    yAxisLabel = text( ...
        'Parent', transformHandle, ...
        'Position', [0 axisLength markerZ], ...
        'String', '+Y Right', ...
        'Color', [0.05 0.42 0.15], ...
        'FontWeight', 'bold', ...
        'FontSize', 9, ...
        'VerticalAlignment', 'bottom');

    %% 8. Configure axes limits, labels, and appearance
    hold(ax, 'on');
    grid(ax, 'on');
    box(ax, 'on');
    axis(ax, 'equal');
    axis(ax, 'vis3d');

    margin = 0.07 * bodyExtent;
    xlim(ax, [bodyMin(1)-margin, bodyMax(1)+margin]);
    ylim(ax, [bodyMin(2)-margin, bodyMax(2)+margin]);
    zlim(ax, [markerZ-margin, bodyMax(3)+margin]);

    set(ax, ...
        'Color', 'w', ...
        'FontSize', 10, ...
        'LineWidth', 0.8, ...
        'XDir', 'normal', ...
        'YDir', 'reverse', ...
        'ZDir', 'reverse');
    % Z_B is positive DOWN, so it must point down on screen. Reversing Y as
    % well keeps the display right-handed (no mirroring). Data are unchanged.

    xlabel(ax, 'X_B  (Forward)');
    ylabel(ax, 'Y_B  (Right Wing)');
    zlabel(ax, 'Z_B  (Down)');
    title(ax, {'F-4 Phantom II - Aircraft Body Coordinate System', ...
        'Top view: +X_B upward, +Y_B right, +Z_B downward into the page'});

    %% 9. Set an exact top-view camera (do not use view(ax,[x y z]))
    cameraDistance = 4 * bodyExtent;
    setF4TopCamera(ax, cameraDistance);

    %% 10. Configure lighting (after the camera is in place)
    try
        lighting(ax, 'gouraud');
        camlight(ax, 'headlight');
        material(ax, 'dull');
    catch
        % Some UIAxes/older graphics configurations may not support all
        % lighting commands. The aircraft mesh remains visible regardless.
    end

    %% 11. Enable mouse orbit for a normal MATLAB figure
    % This changes the camera only; it does not change the aircraft attitude.
    if createdFigure
        try
            rotate3d(fig, 'on');
        catch
            % Mouse orbit can be enabled manually with: rotate3d on
        end
    end

    %% 12. Return handles and geometry for later use in App Designer
    F4 = struct();
    F4.Figure = fig;
    F4.Axes = ax;
    F4.Transform = transformHandle;
    F4.Patch = aircraftPatch;
    F4.Faces = faces;
    F4.VerticesBody = verticesBody;
    F4.OriginSTL = originSTL;
    F4.STLToBodyRotation = R_B_STL;
    F4.BoundingBoxBody = [bodyMin; bodyMax];
    F4.STLFile = stlFile;
    F4.AxisMarker = struct( ...
        'XLine', xAxisLine, ...
        'YLine', yAxisLine, ...
        'XLabel', xAxisLabel, ...
        'YLabel', yAxisLabel);
    F4.ResetTopView = @() setF4TopCamera(ax, cameraDistance);
end


function setF4TopCamera(ax, cameraDistance)
%SETF4TOPCAMERA Set the camera so +X is up-screen and +Y is right-screen.
    if ~isgraphics(ax)
        return;
    end

    camproj(ax, 'orthographic');
    camtarget(ax, [0 0 0]);
    campos(ax, [0 0 -cameraDistance]);
    camup(ax, [1 0 0]);

    % Lock the camera pose so MATLAB does not restore an automatic oblique view.
    set(ax, ...
        'CameraPositionMode', 'manual', ...
        'CameraTargetMode', 'manual', ...
        'CameraUpVectorMode', 'manual', ...
        'CameraViewAngleMode', 'auto');

    % Fit once, then freeze so the model does not change size while orbiting.
    drawnow;
    set(ax, 'CameraViewAngleMode', 'manual');
end
