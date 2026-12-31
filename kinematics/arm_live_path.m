function [liveData,liveEnd,plan]=arm_live_path()
% Time, five revolute commands (deg), two rack commands (m), payload XYZ (m).
root=fileparts(mfilename('fullpath'));
oldpath=path; restore=onCleanup(@()path(oldpath));
folder=fullfile(root,'Robot5_Evaluation','Robot5_Evaluation');
if isfile(fullfile(folder,'r5_plan.m')),addpath(folder);end
cfg.boxes=[];pick=[160 -60 80];place=[185 70 80];
P=r5_plan(pick,place,16,cfg.boxes);
assert(isfinite(P.cost),'Plan rejected at step %d (%s)',P.step,char(P.why));
% Stage 5 uses the same rounded joint transfer as firmware.
t=P.t;Q=P.Q;stage=P.stage;xyz=P.xyz;
rV=P.ratios(1);rA=P.ratios(2);
assert(max(vecnorm(P.xyz-P.ref,2,2),[],'omitnan')<1e-4 && max(abs(Q(end,:)))<1e-6,'Reference mismatch');
r5_plots(t,Q);
commands=zeros(numel(t),7);
for j=1:numel(t)
    [~,~,~,commands(j,:)]=DH_Robot5(Q(j,:));
end
% Prescribed pick-and-carry, not a friction/contact simulation.
ball=xyz;ball(stage<=3,:)=repmat(pick,nnz(stage<=3),1);
ball(stage>=7,:)=repmat(place,nnz(stage>=7),1);
W=base_world();ballWorld=(ball*W(1:3,1:3)'+W(1:3,4)')/1000;
rows=[commands ballWorld];
liveEnd=t(end)+1;
liveData=[0 rows(1,:);t+.5 rows;liveEnd rows(end,:)];
plan=struct('t',t,'stage',stage,'Q',Q,'xyz',xyz,'ball',ball,'vRatio',rV,'aRatio',rA);
end
