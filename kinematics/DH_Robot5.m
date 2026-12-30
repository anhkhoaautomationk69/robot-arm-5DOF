function [T,DH,gap,sm] = DH_Robot5(q)
% q = [base shoulder elbow roll closing], degrees from CAD Home.
% mm, deg. Standard DH. Positive shoulder raises link, positive elbow
% raises forearm relative to upper arm. No motor control or limit checks.
if nargin==0, q=zeros(1,5); end
validateattributes(q,{'numeric'},{'real','finite','vector','numel',5});
DH=[q(1) 119.650001 -0.000008314 -90
   -114.106992392-q(2) 0 110.000650724 0
   -158.417158264-q(3) 15.000030895 -0.813166066 90
    92.026467921+q(4) 178.254832626 0 0];
T=eye(4);
for i=1:4
 t=DH(i,1); d=DH(i,2); a=DH(i,3); h=DH(i,4);
 c=cosd(t); s=sind(t); C=cosd(h); S=sind(h);
 T=T*[c -s*C s*S a*c;s c*C -c*S a*s;0 S C d;0 0 0 1];
end
T(1:3,4)=T(1:3,4)+T(1:3,1:3)*[-0.0000495;0.00000549;0];
% Ideal symmetric racks. 12 teeth, pitch pi mm. No backlash model.
slide=6*deg2rad(q(5));
gap=20.4-2*slide;
% Simscape Rz in deg ordered Revolute ... Revolute4, then Pz in m.
sm=[103.170064006-q(5),-2.026467921-q(4),111.621221851-q(3),...
 -24.145372506-q(2),30.447169432+q(1),slide/1000,slide/1000];
end

