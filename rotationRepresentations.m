function s = rotationRepresentations(T)
% Zipfel 4.1: passive T_BA, active R expressed in A = T_BA'.
validateattributes(T,{'numeric'},{'real','finite','size',[3 3]});
if norm(T*T'-eye(3),'fro')>1e-8 || abs(det(T)-1)>1e-8
    error('Input must be a proper orthogonal DCM (tolerance 1e-8).');
end
R=T';
% Largest quaternion component extraction, robust near 180 degrees.
d=[1+trace(R);1+2*R(1,1)-trace(R);1+2*R(2,2)-trace(R);1+2*R(3,3)-trace(R)];
[~,k]=max(d); q=zeros(4,1); q(k)=sqrt(max(d(k),0))/2; a=4*q(k);
switch k
case 1, q(2:4)=[R(3,2)-R(2,3);R(1,3)-R(3,1);R(2,1)-R(1,2)]/a;
case 2, q([1 3 4])=[R(3,2)-R(2,3);R(1,2)+R(2,1);R(1,3)+R(3,1)]/a;
case 3, q([1 2 4])=[R(1,3)-R(3,1);R(1,2)+R(2,1);R(2,3)+R(3,2)]/a;
case 4, q(1:3)=[R(2,1)-R(1,2);R(1,3)+R(3,1);R(2,3)+R(3,2)]/a;
end
q=q/norm(q); if q(1)<0, q=-q; end
v=norm(q(2:4)); gamma=2*atan2(v,q(1)); n=[1;0;0]; if v>1e-12, n=q(2:4)/v; end
pitch=atan2(-T(1,3),hypot(T(1,1),T(1,2)));
locked=hypot(T(1,1),T(1,2))<1e-8;
if locked, e=[atan2(-T(2,1),T(2,2));pitch;0]; else, e=[atan2(T(1,2),T(1,1));pitch;atan2(T(2,3),T(3,3))]; end
s=struct('T',T,'R',R,'q',q,'axis',n,'angle',gamma,'euler',e,'locked',locked,'axisDefined',v>1e-12,'orthError',norm(T*T'-eye(3),'fro'),'determinant',det(T));
end
