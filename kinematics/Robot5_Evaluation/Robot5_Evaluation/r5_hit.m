function hit=r5_hit(q,tcp,boxes)
% Conservative geometry from robot_app.c collision().
c=cosd(q(1));s=sind(q(1));u=114.106992392+q(2);v=2.524150655+sum(q(2:3));
re=-.000008314+110.000650724*cosd(u);
n=[c*cosd(v) s*cosd(v) sind(v)];
p=[0 0 119.650001
   re*c-15.000030895*s re*s+15.000030895*c 119.650001+110.000650724*sind(u)
   tcp-(178.254832626-95.561902626)*n
   tcp+15*n];
radius=[28 27 33]; hit=true;
for i=1:3
    r=radius(i);a=p(i,:);b=p(i+1,:);
    if min(a(3),b(3))<=r || (i>1 && slab(a,b,r,[-65 -65 0 65 65 65])),return;end
    for j=1:size(boxes,1)
        if slab(a,b,r,boxes(j,:)),return;end
    end
end
w=p(1,:)+(0:11)'/11*(p(2,:)-p(1,:))-p(3,:);
d=p(4,:)-p(3,:);
h=min(1,max(0,w*d'/(d*d')));
hit=any(sum((w-h*d).^2,2)<63^2);
end

function yes=slab(a,b,r,B)
d=b-a;lo=B(1:3)-r-a;hi=B(4:6)+r-a;
flat=abs(d)<1e-5;
if any(flat & (lo>0 | hi<0)),yes=false;return;end
x=lo(~flat)./d(~flat);y=hi(~flat)./d(~flat);
yes=max([0 min(x,y)])<=min([1 max(x,y)]);
end
