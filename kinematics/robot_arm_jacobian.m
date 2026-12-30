function [J,Jt,info]=robot_arm_jacobian(q,g,frame)
% Geometric Jacobian with joint rates in rad/s.
if nargin<2,g=0;end
if nargin<3,frame='base';end
[T,A]=robot_arm_dh(q,g); B=eye(4); J=zeros(6,4); sign=[1 -1 -1 1];
for k=1:4
 z=B(1:3,3)*sign(k);
 J(:,k)=[cross(z,T(1:3,4)-B(1:3,4));z];B=A{k};
end
if strcmpi(frame,'world'),W=base_world();R=W(1:3,1:3);J=blkdiag(R,R)*J;end
Jt=[J(1:3,:);0 0 0 1]; info.detJv=det(Jt);info.manip=abs(info.detJv);info.cond=cond(J(1:3,1:3));
end
