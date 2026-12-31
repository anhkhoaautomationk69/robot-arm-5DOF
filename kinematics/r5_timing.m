function [ticks,scale,rho,jmax]=r5_timing(Q,floorTime,curved,dt)
% Segment samples include both endpoints, uniformly spaced in normalized time.
v=[65 45 50 75 65]; a=[130 90 100 150 130]; jmax=[1000 700 800 1200 1000];
n=size(Q,1)-1; ticks=Inf;scale=0;rho=0;
if n<3 || size(Q,2)~=5 || ~all(isfinite(Q),'all'),return;end
% Same 3x3 translational Jacobian as pathScale, in the rotating base frame.
u=114.106992392+Q(:,2); b=2.524150655+Q(:,2)+Q(:,3); t=92.026467921+Q(:,4);
off=-.813166066-.0000495*cosd(t)-.00000549*sind(t);
y=15.000030895-.0000495*sind(t)+.00000549*cosd(t);
z=178.254832626*sind(b)-off.*cosd(b); w=178.254832626*cosd(b)+off.*sind(b);
h=110.000650724*sind(u)+z; x=110.000650724*cosd(u)+w; r=x-.000008314;
det2=z.*x-h.*w; rr=r.^2+y.^2;
den=sqrt((h.^2+x.^2+z.^2+w.^2+rr).*(det2.^2+rr.*(x.^2+w.^2)+r.^2.*(h.^2+z.^2)));
eta=abs(r.*det2)./den;
if any(~isfinite(eta)),return;end
rho=min(eta);
if rho<.010,return;end
scale=min(.35+.65*(rho-.010)/.050,1-.25*min(1,max(0,(sqrt(max(rr))-150)/130)));
d=abs(Q(end,:)-Q(1,:));
T=max([.36 floorTime 1.875*d./v sqrt(5.773503*d./a) (60*d./jmax).^(1/3)]);
if curved
    D=diff(Q)*n; A=diff(D)*n; G=diff(A)*n;
    T=max([T 1.10*max(abs(D))./v sqrt(1.15*max(abs(A))./a) (1.25*max(abs(G))./jmax).^(1/3)]);
end
ticks=ceil(T/(dt*scale));
if ticks*dt>600,ticks=Inf;end
end
