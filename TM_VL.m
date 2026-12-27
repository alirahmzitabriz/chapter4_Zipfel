function T_VL = TM_VL(heading, flight_path)
%TM_VL Flight-path coordinates from fixed local-level coordinates (Zipfel Eq. 3.29).
%   Under the local-level assumption, the same path-angle form as T_VG is used.
%   v_V = T_VL * v_L. ANGLES ARE IN RADIANS.

T_VL = TM_VG(heading, flight_path);
end
