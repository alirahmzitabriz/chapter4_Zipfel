function s=simulateAttitude(ypr,w,alpha,duration,step,rt,at)
% Independent DCM, Euler 321 and scalar-first active quaternion propagation.
% Inputs degrees, degrees/s, degrees/s^2; outputs SI radians internally.
validateattributes([ypr(:);w(:);alpha(:)],{'numeric'},{'real','finite','numel',9});
validateattributes([duration step rt at],{'numeric'},{'real','finite','positive'});
assert(duration/step<=20000,'Too many output samples.');
ypr=deg2rad(ypr(:)); w=deg2rad(w(:)); alpha=deg2rad(alpha(:));
t=linspace(0,duration,max(2,ceil(duration/step)+1))'; R0=rotationTensorFromEulerAngles(ypr(1),ypr(2),ypr(3)); z=rotationRepresentations(R0');
opt=odeset('RelTol',rt,'AbsTol',at); clock=tic;
c=tic; [~,d]=ode45(@(t,x)reshape(reshape(x,3,3)*sk(w+alpha*t),9,1),t,R0(:),opt); s.seconds(1)=toc(c);
c=tic; [~,q]=ode45(@(t,x)qrhs(x,w+alpha*t),t,z.q,opt); s.seconds(2)=toc(c);
c=tic; e=nan(numel(t),3); stop=NaN;
if abs(cos(ypr(2)))>1e-3
 [te,ee,ev]=ode45(@(t,x)erhs(x,w+alpha*t),t,ypr([3 2 1]),odeset(opt,'Events',@(t,x)sing(t,x,sign(cos(ypr(2)))), 'MaxStep',min(step,0.25/max(norm(w)+duration*norm(alpha),eps))));
 [ok,loc]=ismember(te,t); e(loc(ok),:)=ee(ok,:); if ~isempty(ev),stop=ev(1); e(t>=stop,:)=NaN; end
else,stop=0;end
s.seconds(3)=toc(c); n=numel(t); s.R=zeros(3,3,n);s.euler=nan(n,3);s.err=nan(n,2);s.orth=zeros(n,1);s.det=zeros(n,1);s.qnorm=abs(vecnorm(q,2,2)-1);
for i=1:n
 D=reshape(d(i,:),3,3); Q=rotationTensorFromQuaternion(q(i,:)'/norm(q(i,:))); s.R(:,:,i)=Q; a=rotationRepresentations(Q');s.euler(i,:)=rad2deg(a.euler(:))';
 s.orth(i)=norm(D'*D-eye(3),'fro');s.det(i)=abs(det(D)-1);[U,~,V]=svd(D);D=U*diag([1 1 det(U*V')])*V';s.err(i,1)=distance(D,Q);
 if all(isfinite(e(i,:))), E=rotationTensorFromEulerAngles(e(i,3),e(i,2),e(i,1));s.err(i,2)=distance(E,Q);end
end
s.t=t;s.rawDCM=d;s.rawQuaternion=q;s.rawEuler=e;s.stop=stop;s.elapsed=toc(clock);
end
function S=sk(w),S=[0 -w(3) w(2);w(3) 0 -w(1);-w(2) w(1) 0];end
function y=qrhs(q,w),y=.5*[-w'*q(2:4);q(1)*w-sk(w)*q(2:4)];end
function y=erhs(x,w),p=x(1);h=x(2);y=[1 sin(p)*tan(h) cos(p)*tan(h);0 cos(p) -sin(p);0 sin(p)/cos(h) cos(p)/cos(h)]*w;end
function [v,term,dir]=sing(~,x,branch),v=branch*cos(x(2))-1e-3;term=1;dir=-1;end
function a=distance(R,Q),M=R'*Q;a=rad2deg(atan2(norm([M(3,2)-M(2,3);M(1,3)-M(3,1);M(2,1)-M(1,2)])/2,(trace(M)-1)/2));end
