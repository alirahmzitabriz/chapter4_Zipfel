function testKinematicsModule
root=fileparts(mfilename('fullpath')); addpath(fullfile(root,'pack')); tic;
c=struct('euler',[0;0;0],'x0',[1;2;3],'v0',[4;0;0],'aB',[2;0;0],'wB',[0;0;0],'duration',2,'dt',.05);
s=simulateKinematics(c); assert(norm(s.x(end,:)'-[13;2;3])<1e-7); assert(max(s.referenceError)<1e-7);
c.x0=zeros(3,1); c.aB=zeros(3,1); c.wB=[0;0;1]; c.duration=pi/2; s=simulateKinematics(c); assert(norm(s.x(end,:)'-[4;4;0])<1e-7); assert(norm(s.aA(1,:)'-[0;4;0])<1e-8);
c.euler=[.3;.2;-.4]; c.wB=[.2;-.3;.4]; c.aB=[.2;.1;-.1]; s=simulateKinematics(c); assert(max(s.referenceError)<1e-7); assert(max(s.transportError)<1e-10); assert(max(s.orth)<1e-10); assert(max(abs(s.det-1))<1e-10);
% Helix and variable-rate analytic cases.
c.euler=zeros(3,1); c.x0=zeros(3,1); c.v0=[20;0;-5]; c.aB=zeros(3,1); c.wB=[0;0;pi/12]; c.duration=48; s=simulateKinematics(c); assert(norm(s.x(end,:)'-[0;0;-240])<1e-6); assert(abs(s.eulerContinuous(end,1)-4*pi)<1e-7);
c.v0=[4;0;0]; c.wB=zeros(3,1); c.aB=[2;0;0]; c.jB=[3;0;0]; c.duration=2; s=simulateKinematics(c); assert(norm(s.x(end,:)'-[16;0;0])<1e-7);
c.v0=zeros(3,1); c.aB=zeros(3,1); c.jB=zeros(3,1); c.alphaB=[0;0;.5]; s=simulateKinematics(c); assert(abs(s.euler(end,1)-1)<1e-7); assert(max(s.referenceError)<1e-7);
% Independent fixed-point circular motion and polynomial translation.
c.euler=zeros(3,1);c.x0=zeros(3,1);c.v0=zeros(3,1);c.aB=zeros(3,1);c.jB=zeros(3,1);c.alphaB=zeros(3,1);c.wB=[0;0;1];c.pointB=[2;0;0];c.duration=pi/2;
s=simulateKinematics(c);assert(norm(s.pointX(end,:)'-[0;2;0])<1e-7);assert(norm(s.pointV(end,:)'-[-2;0;0])<1e-7);assert(norm(s.pointA(end,:)'-[0;-2;0])<1e-7);assert(norm(s.eulerRates(end,:)'-[1;0;0])<1e-7);
c.pointB=zeros(3,1);c.wB=zeros(3,1);c.v0=[20;0;0];c.aB=[2;0;0];c.jB=[.5;0;0];c.duration=10;s=simulateKinematics(c);assert(abs(s.x(end,1)-383.333333333333)<1e-7);assert(abs(s.vA(end,1)-65)<1e-8);assert(abs(s.aA(end,1)-7)<1e-8);
c.aB=zeros(3,1);c.jB=zeros(3,1);c.alphaB=[0;0;pi/60];s=simulateKinematics(c);assert(abs(s.euler(end,1)-5*pi/6)<1e-7);assert(abs(norm(s.aA(end,:))-10*pi/3)<1e-7);
ref=integral(@(t)20*cos(pi*t.^2/120),0,10);refY=integral(@(t)20*sin(pi*t.^2/120),0,10);assert(norm(s.x(end,:)-[ref refY 0])<1e-6);
fprintf('Kinematics module tests passed in %.4f s\n',toc);
end
