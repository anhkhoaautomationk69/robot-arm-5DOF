function [T,Ti,P,Tw]=robot_arm_dh(q,g)
% Standard DH in mm and degrees. Ti{4} precedes the tiny tool correction.
if nargin<2, g=0; end
if nargin<1, q=zeros(1,4); end
folder=fullfile(fileparts(mfilename('fullpath')),'..','Simscape');
if isempty(which('DH_Robot5')), addpath(folder); end
[T,P]=DH_Robot5([q(:)' g]);
Ti=cell(1,4); A=eye(4);
for i=1:4
 t=P(i,1); d=P(i,2); a=P(i,3); h=P(i,4);
 c=cosd(t); s=sind(t); C=cosd(h); S=sind(h);
 A=A*[c -s*C s*S a*c;s c*C -c*S a*s;0 S C d;0 0 0 1];
 Ti{i}=A;
end
Tw=base_world()*T;
end
