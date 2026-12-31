function W=base_world()
% Map homogeneous points from robot base to CAD world, in mm.
y=[.882809584;0;.469731027]; y=y/norm(y); z=[0;1;0];
W=[cross(y,z) y z [-63.916377;0;87.667159];0 0 0 1];
end
