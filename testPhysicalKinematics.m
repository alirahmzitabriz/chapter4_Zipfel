function testPhysicalKinematics()
% Independent physical checks of Zipfel 4.36, 4.37, 4.66 and 4.77.
T=TM_BG(0.7,-0.4,0.2); w=[0.3;-0.2;0.4];
[dT,~]=dCMKinematicsRHS(T,w);
xI=[1;2;3]; xB=T*xI;
assert(norm(rotationalTimeDerivativeVector(xB,dT*xI,T,dT,eye(3)))<1e-12);
XI=[1 2 3;4 5 6;7 8 9]; XB=T*XI*T.';
dXB=dT*XI*T.'+T*XI*dT.';
assert(norm(rotationalTimeDerivativeTensor(XB,dXB,T,dT,eye(3)),'fro')<1e-12);
q=eulerAnglesToQuaternion(0.7,-0.4,0.2);
qd=quaternionKinematicsRHS(q,w); h=1e-6;
qp=q+h*qd; qm=q-h*qd;
Tp=rotationTensorFromQuaternion(qp/norm(qp)).';
Tm=rotationTensorFromQuaternion(qm/norm(qm)).';
assert(norm((Tp-Tm)/(2*h)-dT,'fro')<1e-8);
end
