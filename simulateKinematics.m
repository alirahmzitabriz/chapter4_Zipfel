function s=simulateKinematics(c)
% Prescribed polynomial body velocity and affine body angular rate.
% A fixed inertial reference; B moving body. SI units, scalar-first quaternion.
% c.euler = [yaw pitch roll] rad; c.x0,c.v0,c.aB,c.wB are 3-vectors.
timer=tic;
if ~isfield(c,'jB'), c.jB=zeros(3,1); end
if ~isfield(c,'alphaB'), c.alphaB=zeros(3,1); end
for name={'euler','x0','v0','aB','wB','jB','alphaB'}
 k=name{1}; validateattributes(c.(k),{'numeric'},{'real','finite','numel',3}); v=c.(k); c.(k)=v(:);
end
if ~isfield(c,'pointB'),c.pointB=zeros(3,1);end
validateattributes(c.pointB,{'numeric'},{'real','finite','numel',3}); c.pointB=c.pointB(:);
if ~isfield(c,'relTol'),c.relTol=1e-10;end
if ~isfield(c,'absTol'),c.absTol=1e-12;end
validateattributes(c.relTol,{'numeric'},{'scalar','real','finite','positive','<=',1e-3});
validateattributes(c.absTol,{'numeric'},{'scalar','real','finite','positive','<=',1e-3});
validateattributes(c.duration,{'numeric'},{'scalar','real','finite','positive'});
validateattributes(c.dt,{'numeric'},{'scalar','real','finite','positive'});
N=max(2,ceil(c.duration/c.dt)+1); if N>10001,error('Maximum 10001 output samples. Increase dt.');end
t=linspace(0,c.duration,N)'; T0=TM_BG(c.euler(1),c.euler(2),c.euler(3)); init=rotationRepresentations(T0);
constantRate=all(c.alphaB==0);
if ~constantRate
 solD=ode45(@dcmRhs,[0 c.duration],reshape(T0',9,1),odeset('RelTol',c.relTol,'AbsTol',c.absTol)); D=deval(solD,t)';
end
sol=ode45(@rhs,[0 c.duration],[c.x0;init.q],odeset('RelTol',c.relTol,'AbsTol',c.absTol)); Y=deval(sol,t)';
s=struct('t',t,'x',Y(:,1:3),'q',Y(:,4:7),'T',zeros(3,3,N),'vA',zeros(N,3),'aA',zeros(N,3),'vB',zeros(N,3),'euler',zeros(N,3),'orth',zeros(N,1),'det',zeros(N,1),'referenceError',zeros(N,1),'qNormError',zeros(N,1),'locked',false(N,1),'transportError',zeros(N,1));
s.pointX=zeros(N,3); s.pointV=s.pointX; s.pointA=s.pointX; s.eulerRates=nan(N,3); s.componentA=s.pointX; s.transportA=s.pointX; s.alphaA=s.pointX; s.wA=s.pointX;
for i=1:N
 q=Y(i,4:7)'; s.qNormError(i)=abs(norm(q)-1); q=q/norm(q); R=rotationTensorFromQuaternion(q); T=R'; z=rotationRepresentations(T); [v,dv,w,W]=inputs(t(i));
 s.T(:,:,i)=T; s.vB(i,:)=v'; s.vA(i,:)=(R*v)'; s.aA(i,:)=(R*(dv+W*v))'; s.euler(i,:)=z.euler'; s.orth(i)=z.orthError; s.det(i)=z.determinant; s.locked(i)=z.locked;
 rho=c.pointB; s.pointX(i,:)=s.x(i,:)+(R*rho)';
 s.pointV(i,:)=s.vA(i,:)+(R*W*rho)';
 s.pointA(i,:)=s.aA(i,:)+(R*(cross(c.alphaB,rho)+W*W*rho))';
 s.componentA(i,:)=(R*dv)'; s.transportA(i,:)=(R*W*v)'; s.wA(i,:)=(R*w)'; s.alphaA(i,:)=(R*c.alphaB)';
 if ~z.locked,s.eulerRates(i,:)=eulerAngleKinematicsRHS(z.euler,w)';end
 if constantRate, ref=T0'*expm(W*t(i)); else, ref=reshape(D(i,:),3,3); end
 s.referenceError(i)=norm(R-ref,'fro'); dT=dCMKinematicsRHS(T,w); s.transportError(i)=norm(rotationalTimeDerivativeVector(v,dv,T,dT,R)-s.aA(i,:)');
end
s.eulerContinuous=unwrap(s.euler,[],1); s.wB=c.wB'+t*c.alphaB'; s.dvB=c.aB'+t*c.jB';
s.referenceMethod='Independent DCM integration'; if constantRate,s.referenceMethod='Analytic matrix exponential';end
s.config=c; s.elapsed=toc(timer);
 function dy=rhs(ti,y)
  q=y(4:7); R=rotationTensorFromQuaternion(q/norm(q)); [v,~,w]=inputs(ti); dy=[R*v;quaternionKinematicsRHS(q,w)];
 end
 function [v,dv,w,W]=inputs(ti)
  v=c.v0+ti*c.aB+0.5*ti^2*c.jB; dv=c.aB+ti*c.jB; w=c.wB+ti*c.alphaB;
  W=[0 -w(3) w(2);w(3) 0 -w(1);-w(2) w(1) 0];
 end
 function d=dcmRhs(ti,y)
  [~,~,~,W]=inputs(ti); d=reshape(reshape(y,3,3)*W,9,1);
 end

end
