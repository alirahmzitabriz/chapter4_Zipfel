function demoChapter3()
%DEMOCHAPTER3 Small demonstration of the Chapter 3 coordinate toolbox.
%   All angles are radians internally; deg2rad is used here for readability.

p = struct();
p.longitude = deg2rad(46.3);
p.latitude = deg2rad(38.1);
p.yaw = deg2rad(20);
p.pitch = deg2rad(3);
p.roll = deg2rad(-2);
p.alpha = deg2rad(5);
p.beta = deg2rad(1.2);
p.heading = deg2rad(24);
p.flight_path = deg2rad(4);

% A sample vector represented in geographic axes.
v_G = [120; 2; 4];

% Convert the vector from G -> B -> W using the generic frame graph.
[T_WG, route] = CoordinateTransform('G','W',p,'G');
v_W = TransformVector(T_WG,v_G);

fprintf('Route: %s\n', strjoin(route,' -> '));
fprintf('T_WG =\n'); disp(T_WG);
fprintf('v_G =\n'); disp(v_G);
fprintf('v_W =\n'); disp(v_W);

[ok, metrics] = CheckRotationMatrix(T_WG);
fprintf('Proper rotation: %d | det(T_WG) = %.12f | orthogonality error = %.3e\n', ...
    ok, metrics.determinant, metrics.orthogonalityError);
end
