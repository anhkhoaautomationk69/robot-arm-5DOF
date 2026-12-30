function test_robot5
rng(5);n=0;
for i=0:200
 q=[-90 -80 -50 -90]+rand(1,4).*[180 110 110 180];
 if i==0,q=zeros(1,4);end
 if ~robot_arm_q_ok(q,16),continue;end
 [T,~,~,Tw]=robot_arm_dh(q,16);
 if i==0,assert(norm(T(1:3,4)-[133.117189;14.999981;228.719684])<1e-4);end
 assert(norm(T-robot_arm_fk_fast(q,16))<1e-7);
 [a,ok]=robot_arm_ik(T(1:3,4),q(4),16);assert(ok && norm(a-q)<1e-5)
 [a,ok]=robot_arm_ik(Tw,16,'Frame','world');assert(ok && norm(a-q)<1e-5)
 J=robot_arm_jacobian(q,16);
 for j=1:4
  e=zeros(1,4);e(j)=1e-4;
  d=(robot_arm_fk_fast(q+e)-robot_arm_fk_fast(q-e))/(2*deg2rad(e(j)));
  W=d(1:3,1:3)*T(1:3,1:3)';
  assert(norm([d(1:3,4);W(3,2);W(1,3);W(2,1)]-J(:,j))<1e-5)
 end
 n=n+1;
end
assert(n>100);fprintf('PASS %d poses\n',n)
end
