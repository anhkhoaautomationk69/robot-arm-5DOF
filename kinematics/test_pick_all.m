function out=test_pick_all(out)
% Offline only. Run test_pick_all without arguments for the entire suite.
% An existing results directory may be supplied to rerun only the comparison.
root=fileparts(mfilename('fullpath'));
prev=path;here=pwd;restore=onCleanup(@()resetPath(prev,here));cd(root);
if nargin==0
    runAllRobot5=true;
    MoRobot
    out=robot5Results;
end
folder=fullfile(root,'Robot5_Evaluation','Robot5_Evaluation');
if ~isfile(fullfile(folder,'r5_hit.m')),folder=fileparts(folder);end
addpath(folder);
data=load(fullfile(out,'motion.mat'),'P','cfg');P=data.P;cfg=data.cfg;
% Baseline stages 1,9 MoveJ; 5 blended. 2,4,6,8 MoveL. 3,7 close/open.
% Replace only stage 5 with a clamped cubic joint spline + quintic time law.
a=find(P.stage==5,1)-1;b=find(P.stage==5,1,'last');
qa=P.Q(a,:);qb=P.Q(b,:);dt=P.dt;
mid=(P.xyz(a,:)+P.xyz(b,:))/2+[0 0 20];
[qm,ok]=robot_arm_ik(mid,0,qa(5));
assert(ok,'Spline waypoint outside IK limits');
qm=[qm qa(5)];
pp=spline([0 .5 1],[(qb-qa)' qa' qm' qb' (qb-qa)']);
u=(0:48)/48;h=u.^3.*(10-15*u+6*u.^2);
[ticks,~,~,jmax]=r5_timing(ppval(pp,h)',P.floor(5),true,dt);
assert(isfinite(ticks),'Spline timing rejected');
N=2*ceil(ticks/2);
for iter=1:15
    u=(0:N)/N;h=u.^3.*(10-15*u+6*u.^2);
    transfer=ppval(pp,h)';
    w=diff(transfer)/dt;
    factor=max([1 1.10*max(abs(w)./P.v) sqrt(1.15*max(abs(diff(w)/dt)./P.a)) (1.25*max(abs(diff(w,2)/dt^2)./jmax)).^(1/3)]);
    if factor<=1+1e-9,break;end
    N=2*ceil(N*factor/2);
end
assert(factor<=1+1e-9,'Unable to retime spline');
Q=[P.Q(1:a,:);transfer(2:end,:);P.Q(b+1:end,:)];
stage=[P.stage(1:a);5*ones(N,1);P.stage(b+1:end)];
t=(0:size(Q,1)-1)'*dt;
xyz=zeros(size(Q,1),3);hit=false(size(t));limits=hit;
pwm=1500+Q.*[-1 -1 -1 -1 1]*(2000/180);
for j=1:size(Q,1)
    q=Q(j,:);T=robot_arm_fk_fast(q(1:4),q(5));xyz(j,:)=T(1:3,4)';
    limits(j)=~robot_arm_q_ok(q(1:4),q(5)) || any(pwm(j,:)<499.99 | pwm(j,:)>2500.01);
    hit(j)=r5_hit(q,xyz(j,:),cfg.boxes);
end
ref=[P.ref(1:a,:);nan(N,3);P.ref(b+1:end,:)];
line=ismember(stage,[2 4 6 8]);
lineError=max(vecnorm(xyz(line,:)-ref(line,:),2,2));
viaError=norm(xyz(a+N/2,:)-mid);
v=diff(Q)/dt;acc=diff(v)/dt;
rV=max(abs(v)./P.v,[],'all');rA=max(abs(acc)./P.a,[],'all');
[ticks,~,rho]=r5_timing(transfer,P.floor(5),true,dt);
rJ=max(abs(diff(acc)/dt)./jmax,[],'all');
passed=isfinite(ticks) && rho>=.01 && rJ<=1.0001 && all(isfinite(Q),'all') && ~any(hit|limits) && rV<=1.0001 && rA<=1.0001 && ...
    lineError<1e-4 && viaError<1e-4 && max(abs(Q(end,:)))<1e-6;
report=table(P.cost,t(end),P.duration(5),N*dt,rV,rA,lineError,viaError,nnz(hit),nnz(limits),passed,...
 'VariableNames',{'baseline_s','spline_s','blendStage5_s','spline5_s','vRatio','aRatio','line_mm','via_mm','hits','limits','pass'});
disp(report);writetable(report,fullfile(out,'spline_metrics.csv'));
kind=["MoveJ","MoveL","Close","MoveL","Spline","MoveL","Open","MoveL","MoveJ"];
motion=reshape(kind(stage),[],1);
writetable(table(t,stage,motion,Q,xyz,pwm,hit,limits),fullfile(out,'spline_path.csv'));
r5_plots(t,Q,out);
fid=fopen(fullfile(out,'summary.txt'),'a');
if fid>=0
    fprintf(fid,'Spline pass = %d, cycle %.2f s, velocity %.4f, acceleration %.4f, collisions %d\n',passed,t(end),rV,rA,nnz(hit));
    fclose(fid);
end
if ~passed,warning('Spline validation failed. Inspect spline_metrics.csv.');end
disp(out)
end
function resetPath(prev,here)
path(prev);cd(here);
end

