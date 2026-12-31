function out=armjaw_workspace(stepDeg,nRandom)
% Offline numerical audit. No Simulink run, serial I/O or motor commands.
% armjaw_workspace() or armjaw_workspace(5,10000) for a denser joint grid.
if nargin<1, stepDeg=10; end
if nargin<2, nRandom=5000; end
validateattributes(stepDeg,{'double'},{'real','finite','scalar','>=',3,'<=',30});
validateattributes(nRandom,{'double'},{'real','finite','integer','scalar','>=',0,'<=',250000});
root=fileparts(mfilename('fullpath'));oldpath=path;seed=rng;
clean=onCleanup(@()restoreEnv(oldpath,seed));
addpath(root,'-begin');
aux=fullfile(root,'Robot5_Evaluation','Robot5_Evaluation');
if ~isfile(fullfile(aux,'r5_hit.m')),aux=fileparts(aux);end
if isfile(fullfile(aux,'r5_hit.m')),addpath(aux,'-begin');end
assert(exist('r5_hit','file')==2,'Missing r5_hit.m');
out=fullfile(root,'WorkspaceResults',char(datetime('now','Format','yyyyMMdd_HHmmss_SSS')));
mkdir(out);rng(5,'twister');
lo=[-90 -80 -50 -90 0];hi=[90 30 60 90 56];
% Include zero and both endpoints, even when stepDeg is not a divisor.
axisGrid=@(k)unique([lo(k):stepDeg:hi(k) 0 hi(k)]);
[a,b,c,d]=ndgrid(axisGrid(1),axisGrid(2),axisGrid(3),[-90 -45 0 45 90]);
gridQ=[a(:) b(:) c(:) d(:)];ng=size(gridQ,1);
% J5 moves the two jaws symmetrically, not the TCP. Include a separate sweep.
Q=[gridQ mod((0:ng-1)',57);lo+rand(nRandom,5).*(hi-lo);zeros(57,4) (0:56)'];
source=[repmat("Grid",ng,1);repmat("Random",nRandom,1);repmat("Jaw",57,1)];
N=size(Q,1);xyz=zeros(N,3);reason=strings(N,1);solved=false(N,1);
ikWhy=strings(N,1);err=nan(N,13);ratio=nan(N,1);vol=ratio;
labels=["CAD_DH_mm","CAD_R_deg","Fast_DH_mm","IK_TCP_mm","IK_R_deg",...
 "J1_deg","J2_deg","J3_deg","J4_deg","Jv_mm_per_rad","Jw_rad_per_rad","Euler_F","Gap_mm"];
C=cadFrames();
fprintf('ArmJaw | %d grid + %d random + 57 J5 samples | %s\n',ng,nRandom,out);
for i=1:N
    if mod(i,2000)==0,fprintf('Checked %d / %d\n',i,N);drawnow limitrate;end
    q=Q(i,1:4);g=Q(i,5);
    [T,~,gap,cmd]=DH_Robot5(Q(i,:));p=T(1:3,4);R=T(1:3,1:3);xyz(i,:)=p';
    [ok,why]=robot_arm_q_ok(q,g);
    if ~ok,reason(i)=string(why);continue;end
    if r5_hit(Q(i,:),xyz(i,:),[]),reason(i)="Collision";continue;end
    reason(i)="Valid";
    B=chain(C,cmd(5:-1:2))*C.tool;
    F=robot_arm_fk_fast(q,g);
    err(i,1:3)=[norm(B(1:3,4)-p) angleError(B(1:3,1:3),R) norm(F(1:3,4)-p)];
    % Same interface as firmware: XYZ plus known J4, not arbitrary 6D IK.
    [qi,ok,whyIK]=robot_arm_ik(p,q(4),g);
    if ok && all(isfinite(qi))
        U=DH_Robot5([qi g]);
        solved(i)=true;
        err(i,4:9)=[norm(U(1:3,4)-p) angleError(U(1:3,1:3),R) abs(mod(qi-q+180,360)-180)];
    else
        ikWhy(i)=string(whyIK.why);
        if ikWhy(i)=="",ikWhy(i)="Nonfinite IK";end
    end
    J=robot_arm_jacobian(q,g);
    [err(i,10),err(i,11)]=jacCheck(q,g,R,J);
    sv=svd(J(1:3,1:3));ratio(i)=sv(end)/max(sv(1),eps);vol(i)=prod(sv);
    err(i,12)=eulerCheck(R);
    err(i,13)=abs(gap-(20.4-1000*sum(cmd(6:7))));
end
ok=reason=="Valid";use=ok & source~="Jaw";success=use & solved;
assert(any(use),'No admissible grid or random poses.');
fprintf('Admissible %d/%d | IK %d/%d (%.3f%%) | J5 separate sweep %d/57\n',...
 nnz(use),ng+nRandom,nnz(success),nnz(use),100*nnz(success)/nnz(use),nnz(ok & source=="Jaw"));
samples=[table(source,reason,solved,ikWhy),array2table([Q xyz err ratio vol],...
 'VariableNames',["J1","J2","J3","J4","J5","X_mm","Y_mm","Z_mm",labels,"SigmaRatio","Manip_mm3"])];
writetable(samples,fullfile(out,'samples.csv'));
summary=statsTable(err,use,labels);disp(summary);writetable(summary,fullfile(out,'metrics.csv'));
counts=groupsummary(samples,{'source','reason','solved'});disp(counts);
writetable(counts,fullfile(out,'counts.csv'));
idx=summary.WorstRow;idx=idx(isfinite(idx));
writetable(samples(idx,:),fullfile(out,'worst_poses.csv'));
save(fullfile(out,'workspace.mat'),'samples','summary','counts','stepDeg','nRandom','lo','hi');
panel('Workspace',2,2);
map3(xyz,err(:,3),use,'FK | Fast vs DH','mm');
map3(xyz,err(:,4),success,'IK | Round trip','mm');
map3(xyz,err(:,10),use,'Jacobian | Central difference','mm/rad');
nexttile;plotted=false;
% Error as a function of radial reach. Keep separate IK denominators.
radius=hypot(xyz(:,1),xyz(:,2));
edges=0:25:(ceil(max(radius(use))/25)+1)*25;
bins=discretize(radius,edges);
profile=nan(numel(edges)-1,8);
for k=1:numel(edges)-1
    selected=use & bins==k;
    profile(k,1:4)=[edges(k) edges(k+1) nnz(selected) nnz(selected & solved)];
    for j=1:2
        col=1+3*(j-1);a=sort(err(selected & isfinite(err(:,col)),col));
        if ~isempty(a),profile(k,3+2*j:4+2*j)=[sqrt(mean(a.^2)) a(end)];end
    end
end
profile=profile(profile(:,3)>0,:);
writetable(array2table(profile,'VariableNames',{'R_min','R_max','Valid','Solved','CAD_RMSE','CAD_Max','IK_RMSE','IK_Max'}),fullfile(out,'radial.csv'));
if evalin('base','exist(''AJCycleInfo'',''var'')')
    z=evalin('base','AJCycleInfo');
    if isstruct(z) && isscalar(z) && all(isfield(z,{'q','t'})) && size(z.q,2)==5 && numel(z.t)==size(z.q,1)
        cycleErrors(z,C,out);
        plot(z.t,z.q);plotted=true;
    end
end
if ~plotted
    P=r5_plan([160 -60 80],[185 70 80],16,[]);
    assert(isfinite(P.cost),'Interpolation rejected: %s',char(P.why));
    plot(P.t,P.Q);
end
title('Interpolation | joint commands');xlabel('s');ylabel('deg');grid on;legend('J1','J2','J3','J4','J5');
publishFig(out);
fprintf('Results saved in %s\n',out);
end

function C=cadFrames()
% Rebuild the CAD chain from ArmJaw import frames, in base coordinates (mm).
ArmJaw_DataFile;
idx=[33 29 27 25];
C.base=base_world()\rigid(smiData.RigidTransform(35));
for k=1:4
    r=smiData.RigidTransform(idx(k));f=smiData.RigidTransform(idx(k)+1);
    assert(startsWith(string(r.ID),"B[") && startsWith(string(f.ID),"F["),'Check ArmJaw frame order.');
    C.B{k}=rigid(r);C.F{k}=eye(4)/rigid(f);
    home(k)=smiData.RevoluteJoint(6-k).Rz.Pos; %#ok<AGROW>
end
% A constant flange-to-tool transform is fitted at Home. Absolute Home bias
% cannot be measured with this comparison.
C.tool=chain(C,home)\DH_Robot5(zeros(1,5));
end
function H=rigid(r)
a=r.axis(:);K=[0 -a(3) a(2);a(3) 0 -a(1);-a(2) a(1) 0];
H=[eye(3)+sin(r.angle)*K+(1-cos(r.angle))*K*K r.translation(:);0 0 0 1];
end
function H=chain(C,angles)
H=C.base;
for k=1:4
    c=cosd(angles(k));s=sind(angles(k));
    H=H*C.B{k}*[c -s 0 0;s c 0 0;0 0 1 0;0 0 0 1]*C.F{k};
end
end
function e=angleError(A,B)
D=A'*B;
e=atan2d(norm([D(3,2)-D(2,3);D(1,3)-D(3,1);D(2,1)-D(1,2)]),trace(D)-1);
end
function [ev,ew]=jacCheck(q,g,R,J)
h=1e-4;D=zeros(6,4);
for k=1:4
    step=zeros(1,4);step(k)=h;
    d=(robot_arm_fk_fast(q+step,g)-robot_arm_fk_fast(q-step,g))/(2*deg2rad(h));
    W=d(1:3,1:3)*R';W=.5*(W-W');
    D(:,k)=[d(1:3,4);W(3,2);W(1,3);W(2,1)];
end
ev=norm(J(1:3,:)-D(1:3,:),'fro');ew=norm(J(4:6,:)-D(4:6,:),'fro');
end
function e=eulerCheck(R)
h=hypot(R(1,1),R(2,1));y=atan2(-R(3,1),h);
if h<1e-10,z=atan2(-R(1,2),R(2,2));x=0;
else,z=atan2(R(2,1),R(1,1));x=atan2(R(3,2),R(3,3));end
Z=[cos(z) -sin(z) 0;sin(z) cos(z) 0;0 0 1];
Y=[cos(y) 0 sin(y);0 1 0;-sin(y) 0 cos(y)];
X=[1 0 0;0 cos(x) -sin(x);0 sin(x) cos(x)];
e=norm(R-Z*Y*X,'fro');
end
function S=statsTable(E,use,labels)
v=nan(size(E,2),6);
for j=1:size(E,2)
    ids=find(use & isfinite(E(:,j)));v(j,1)=numel(ids);
    if isempty(ids),continue;end
    [a,k]=sort(E(ids,j));
    v(j,2:end)=[mean(a) sqrt(mean(a.^2)) a(ceil(.95*numel(a))) a(end) ids(k(end))];
end
S=[table(labels(:),'VariableNames',{'Metric'}) array2table(v,'VariableNames',{'Count','MeanAbs','RMSE','P95','Max','WorstRow'})];
end
function panel(n,r,c)
figure('Name',n,'Color','w','NumberTitle','off','Position',[60 65 1180 740]);
tiledlayout(r,c,'TileSpacing','compact','Padding','compact');
end
function spaceAxes()
axis equal;grid on;view(38,25);xlabel('X (mm)');ylabel('Y (mm)');zlabel('Z (mm)');
end
function map3(p,z,use,caption,unit)
nexttile;ids=find(use & isfinite(z));
if isempty(ids),title([caption ' | no data']);return;end
[~,order]=sort(z(ids));ids=ids(order);
scatter3(p(ids,1),p(ids,2),p(ids,3),9,z(ids),'filled');
spaceAxes();title(caption);colormap(gca,parula(256));c=colorbar;c.Label.String=unit;
end
function publishFig(out)
f=gcf;exportgraphics(f,fullfile(out,[f.Name '.png']),'Resolution',200);
end
function cycleErrors(z,C,out)
t=z.t(:);n=numel(t);q=z.q;E=nan(n,3);
for i=1:n
    [T,~,~,cmd]=DH_Robot5(q(i,:));
    B=chain(C,cmd(5:-1:2))*C.tool;F=robot_arm_fk_fast(q(i,1:4),q(i,5));
    E(i,1:2)=[norm(B(1:3,4)-T(1:3,4)) norm(F(1:3,4)-T(1:3,4))];
    [a,ok]=robot_arm_ik(T(1:3,4),q(i,4),q(i,5));
    if ok
        U=DH_Robot5([a q(i,5)]);E(i,3)=norm(U(1:3,4)-T(1:3,4));
    end
end
writetable(array2table([t q E],'VariableNames',{'s','J1','J2','J3','J4','J5','CAD_DH_mm','FK_mm','IK_mm'}),fullfile(out,'cycle_reference.csv'));
end
function restoreEnv(oldpath,seed)
path(oldpath);rng(seed);
end
