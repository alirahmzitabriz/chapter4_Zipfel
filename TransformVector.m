function v_target = TransformVector(T_target_source, v_source)
%TRANSFORMVECTOR Transform a 3-vector between coordinate systems.
%   v_target = TransformVector(T_target_source, v_source)
%   Convention: v_target = T_target_source * v_source.
%   A row-vector input is returned as a row vector; a column input as column.

validateattributes(T_target_source, {'numeric'}, {'real','finite','size',[3 3]});
validateattributes(v_source, {'numeric'}, {'real','finite','vector','numel',3});
wasRow = isrow(v_source);
v_target = T_target_source * v_source(:);
if wasRow
    v_target = v_target.';
end
end
