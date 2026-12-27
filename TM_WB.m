function T_WB = TM_WB(alpha, beta)
%TM_WB Aircraft-wind coordinates from body coordinates (Zipfel Eq. 3.18).
%   Composed through the stability system: T_WB = T_WS * T_SB.
%   v_W = T_WB * v_B. ANGLES ARE IN RADIANS.

T_WB = ComposeFrameMatrices(TM_WS(beta), TM_SB(alpha));
end
