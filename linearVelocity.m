function v_BA_D = linearVelocity(s_BA_C, ds_BA_dt_C, T_CA, dT_CA, T_DC)
%LINEARVELOCITY Linear velocity from Zipfel Eq. (4.40) and Eq. (4.36).
    v_BA_D=rotationalTimeDerivativeVector(s_BA_C,ds_BA_dt_C,T_CA,dT_CA,T_DC);
end
