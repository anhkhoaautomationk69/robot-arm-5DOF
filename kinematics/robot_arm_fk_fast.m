function [T,Tw]=robot_arm_fk_fast(q,g)
if nargin<2, g=0; end
if nargin<1, q=zeros(1,4); end
validateattributes(g,{'numeric'},{'scalar','real','finite'});
a=q(1); u=114.106992392+q(2); v=2.524150655+q(2)+q(3); t=92.026467921+q(4);
X=[cosd(a);sind(a);0]; Y=[-sind(a);cosd(a);0]; Z=[0;0;1];
F=sind(v)*X-cosd(v)*Z; N=cosd(v)*X+sind(v)*Z;
R=[F*cosd(t)+Y*sind(t),Y*cosd(t)-F*sind(t),N];
p=119.650001*Z-0.000008314*X+15.000030895*Y+110.000650724*(cosd(u)*X+sind(u)*Z) ...
  -0.813166066*F+178.254832626*N+R*[-0.0000495;0.00000549;0];
T=[R p;0 0 0 1]; Tw=base_world()*T;
end
