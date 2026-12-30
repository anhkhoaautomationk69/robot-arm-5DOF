function [q,ok,info]=robot_arm_ik(target,varargin)
% Base TCP [x y z], roll increment, grip. Or T, grip. Forward elbow-up.
full=isequal(size(target),[4 4]); args=varargin; g=0; psi=0;
if ~full && ~isempty(args) && isnumeric(args{1}), psi=args{1};args(1)=[];end
if ~isempty(args) && isnumeric(args{1}), g=args{1};args(1)=[];end
ip=inputParser;addParameter(ip,'Frame','base');addParameter(ip,'CheckLimits',true);
addParameter(ip,'Elbow','up');parse(ip,args{:});
assert(any(strcmpi(ip.Results.Elbow,{'up','auto'})),'Only elbow-up matches firmware');
assert(any(strcmpi(ip.Results.Frame,{'base','world'})));
if full, T=target;else, T=eye(4); T(1:3,4)=target(:);end
if strcmpi(ip.Results.Frame,'world'), T=base_world()\T;end
p=T(1:3,4); q=nan(1,4);ok=false;
info=struct('why','outside workspace','posErr',inf,'oriErr',NaN,'elbow','up');
if any(~isfinite([T(:);psi;g])),return;end
if full
 N=T(1:3,3); Y=[-N(2);N(1);0];
 if norm(Y)<1e-7, return; end
 Y=Y/norm(Y);
 if dot(Y,p)<0,Y=-Y;end
 psi=atan2d(Y'*T(1:3,1),cross(Y,N)'*T(1:3,1))-92.026467921;
end
wrap=@(d)mod(d+180,360)-180;
t=92.026467921+psi;
b=-.813166066-.0000495*cosd(t)-.00000549*sind(t);
y=15.000030895-.0000495*sind(t)+.00000549*cosd(t);
r2=p(1)^2+p(2)^2-y^2;if r2<=0,return;end
r=sqrt(r2);x=r+.000008314;h=p(3)-119.650001;L=110.000650724;D=178.254832626;l=hypot(D,b);
c=(x*x+h*h-L*L-l*l)/(2*L*l);if abs(c)>1+1e-9,return;end
delta=-acosd(max(-1,min(1,c)));
q=wrap([atan2d(p(2),p(1))-atan2d(y,r),atan2d(h,x)-atan2d(l*sind(delta),L+l*cosd(delta))-114.106992392,...
 delta-atan2d(-b,D)+114.106992392-2.524150655,psi]);
A=robot_arm_fk_fast(q,g); info.posErr=norm(A(1:3,4)-p);
if full
 info.oriErr=acosd(min(1,max(-1,(trace(A(1:3,1:3)'*T(1:3,1:3))-1)/2)));
 if info.oriErr>1e-4,info.why='unreachable orientation';return;end
end
if ip.Results.CheckLimits,[ok,info.why]=robot_arm_q_ok(q,g);else,ok=true;info.why='';end
end
