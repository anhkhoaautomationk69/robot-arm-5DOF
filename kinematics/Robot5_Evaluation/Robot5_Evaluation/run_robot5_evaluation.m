function out=run_robot5_evaluation(withVision,python)
% Run with false for MATLAB only. No hardware.
if nargin<1,withVision=true;end
if nargin<2
 python=fullfile(getenv('USERPROFILE'),'STM32CubeIDE','workspace_1.18.0','RobotArm_4DOF','Vision','.venv','Scripts','python.exe');
 if ~isfile(python),python='python';end
end
root=fileparts(mfilename('fullpath'));
old=path;seed=rng;restore=onCleanup(@()cleanup(old,seed));
addpath(fileparts(fileparts(root)));
addpath(fullfile(root,'model'),'-begin');rng(5);
out=fullfile(root,'results',char(datetime('now','Format','yyyyMMdd_HHmmss_SSS')));
mkdir(out);disp(out);
cfg=jsondecode(fileread(fullfile(root,'Vision','station.json')));
M=table('Size',[0 4],'VariableTypes',{'string','double','double','logical'},...
 'VariableNames',{'Metric','Value','UpperLimit','Pass'});
lo=[-90 -80 -50 -90 0];hi=[90 30 60 90 56];
Q=[zeros(1,5);lo+rand(400,5).*(hi-lo)];
n=size(Q,1);E=nan(n,6);xyz=zeros(n,3);valid=false(n,1);solved=valid;
for i=1:n
 q=Q(i,1:4);g=Q(i,5);
 T=robot_arm_dh(q,g);F=robot_arm_fk_fast(q,g);R=T(1:3,1:3);
 p=T(1:3,4);xyz(i,:)=p';
 E(i,1:2)=[norm(p-F(1:3,4)) norm(R-F(1:3,1:3),'fro')];
 valid(i)=robot_arm_q_ok(q,g);
 if valid(i)
  [b,ok]=robot_arm_ik(p,q(4),g);solved(i)=ok;
  if ok,B=robot_arm_fk_fast(b,g);E(i,3)=norm(B(1:3,4)-p);end
 end
 J=robot_arm_jacobian(q,g);D=zeros(6,4);
 for j=1:4
  e=zeros(1,4);e(j)=1e-4;
  d=(robot_arm_fk_fast(q+e,g)-robot_arm_fk_fast(q-e,g))/(2*deg2rad(e(j)));
  W=d(1:3,1:3)*R';
  D(:,j)=[d(1:3,4);W(3,2);W(1,3);W(2,1)];
 end
 E(i,4:5)=[norm(J(1:3,:)-D(1:3,:),'fro') norm(J(4:6,:)-D(4:6,:),'fro')];
 h=hypot(R(1,1),R(2,1));
 if h>1e-10
  z=atan2(R(2,1),R(1,1));y=atan2(-R(3,1),h);x=atan2(R(3,2),R(3,3));
  Z=[cos(z) -sin(z) 0;sin(z) cos(z) 0;0 0 1];
  Y=[cos(y) 0 sin(y);0 1 0;-sin(y) 0 cos(y)];
  X=[1 0 0;0 cos(x) -sin(x);0 sin(x) cos(x)];
  E(i,6)=norm(R-Z*Y*X,'fro');
 end
end
names=["FK_mm","Rotation_F","IK_mm","Jv_mm_rad","Jw_rad_rad","Euler_F"];
tol=[1e-6 1e-9 1e-4 1e-5 1e-7 1e-9];
for j=1:6,check(names(j),max(E(:,j),[],'omitnan'),tol(j));end
check("IK_missed",nnz(valid & ~solved),0);check("Euler_skipped",nnz(isnan(E(:,6))),0);
writetable(array2table([Q xyz valid solved E],'VariableNames', ...
 ["J1","J2","J3","J4","J5","X","Y","Z","Valid","Solved",names]),fullfile(out,'poses.csv'));
src=[160 -60 cfg.pick_z];dst=reshape(cfg.bins.RED,1,3);g=cfg.grip.RED;
P=r5_plan(src,dst,g,cfg.boxes);
assert(isfinite(P.cost),'Reference path rejected at stage %d (%s)',P.step,char(P.why));
t=P.t;dt=P.dt;V=diff(P.Q)/dt;A=diff(V)/dt;
vr=abs(V)./P.v;ar=abs(A)./P.a;
lineErr=vecnorm(P.xyz-P.ref,2,2);
check("V_ratio",max(vr,[],'all'),1.0001);check("A_ratio",max(ar,[],'all'),1.0001);
check("Cartesian_mm",max(lineErr,[],'omitnan'),1e-4);
check("Home_deg",max(abs(P.Q(end,:))),1e-6);
check("PWM_violations",nnz(P.pwm<499.99 | P.pwm>2500.01),0);
check("Jerk_ratio",P.ratios(3),1.0001);
check("Singularity_violations",nnz(P.minRho<.01),0);
r5_plots(t,P.Q,out);
box=[150 -70 65 170 -50 95];blocked=r5_plan(src,dst,g,box);
check("Blocked_path_accepted",isfinite(blocked.cost) || blocked.why~="collision",0);
hits=false(numel(t),2);
for i=1:numel(t)
 hits(i,:)=[r5_hit(P.Q(i,:),P.xyz(i,:),[]) r5_hit(P.Q(i,:),P.xyz(i,:),box)];
end
check("Clear_path_hits",sum(hits(:,1)),0);check("Obstacle_missed",~any(hits(:,2)),0);
writetable(array2table([t P.stage P.Q P.xyz P.pwm lineErr hits],'VariableNames',...
 ["s","stage","J1","J2","J3","J4","J5","X","Y","Z","PWM"+(1:5),"line_mm","clearHit","boxHit"]),fullfile(out,'trajectory.csv'));
save(fullfile(out,'motion.mat'),'P','V','A','E','Q','valid','solved','hits','cfg');
visionStatus="SKIPPED";
if withVision
 try
  r5_vision(root,python,out,@check);
  visionStatus="COMPLETED";
 catch err
  visionStatus="ERROR";check("Vision_execution",1,0);
  warning('%s',getReport(err,'extended','hyperlinks','off'));
 end
end
if ~all(M.Pass),warning('Failed checks in metrics.csv');end
writetable(M,fullfile(out,'metrics.csv'));
writelines(visionStatus,fullfile(out,'vision_status.txt'));
disp(out);
 function check(key,val,limit)
  M(end+1,:)={string(key),double(val),limit,isfinite(val)&&val<=limit};
 end
end
function cleanup(old,seed)
path(old);rng(seed);
end


