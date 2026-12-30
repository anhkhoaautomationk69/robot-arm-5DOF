function [ok,why]=robot_arm_q_ok(q,g)
if nargin<2, g=0; end
ok=false; why='joint limits';
a=[q(:)' g];
if numel(a)~=5 || any(~isfinite(a)) || any(a<[-90 -80 -50 -90 0]-.001 | a>[90 30 60 90 56]+.001), return; end
T=robot_arm_fk_fast(q,g);
v=2.524150655+q(2)+q(3);
zw=119.650001+110.000650724*sind(114.106992392+q(2))+95.561902626*sind(v)+.813166066*cosd(v);
why='wrist or TCP below limit';
if zw<65 || T(3,4)<0, return; end
why='rear branch';
if [cosd(q(1)) sind(q(1))]*T(1:2,4)<=.001, return; end
ok=true; why='';
end
