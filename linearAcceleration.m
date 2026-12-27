function a_BA_D = linearAcceleration(v_BA_C, dv_BA_dt_C, T_CA, dT_CA, T_DC)
%LINEARACCELERATION Linear acceleration from Zipfel Eq. (4.43).
    a_BA_D=rotationalTimeDerivativeVector(v_BA_C,dv_BA_dt_C,T_CA,dT_CA,T_DC);
end
