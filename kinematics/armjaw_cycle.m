function armjaw_cycle(cycles,speed)
% Run in MATLAB R2025a: armjaw_cycle or armjaw_cycle(3,1).
% In-memory actuation of the imported ArmJaw model. No hardware or file save.
% Stop with the square Stop button. Close without saving to restore the import.
if nargin<1,cycles=Inf;end
if nargin<2,speed=1;end
validateattributes(cycles,{'double'},{'scalar','real','positive','nonnan'});
assert(isinf(cycles)||cycles==fix(cycles),'Specify a positive integer or Inf.');
validateattributes(speed,{'double'},{'scalar','real','finite','positive','<=',5});
root=fileparts(mfilename('fullpath'));
cd(root);
m='ArmJaw';
source=fullfile(root,[m '.slx']);
assert(isfile(source)&&isfile('ArmJaw_DataFile.m'),'ArmJaw import is missing.');
if bdIsLoaded(m)
    assert(strcmpi(get_param(m,'FileName'),source),'Another ArmJaw is open. Close it first.');
    assert(strcmp(get_param(m,'SimulationStatus'),'stopped'),'Stop the active simulation first.');
end
aux=fullfile(root,'Robot5_Evaluation','Robot5_Evaluation');
if ~isfile(fullfile(aux,'r5_hit.m')),aux=fileparts(aux);end
prior=path;clean=onCleanup(@()path(prior));
if isfile(fullfile(aux,'r5_hit.m')),addpath(aux,'-end');end
assert(exist('r5_hit','file')==2,'Missing r5_hit.m');
% Four passes per period. Each row is the target pose after J5.
% An axis holds its last target until its next turn; no dwell or reset jump.
% Wide simulation sweeps in degrees, not physical servo calibration.
% Pair shoulder down with elbow up. Avoid both lowering the tool together.
% J2 first moves at J3=0; it returns at the held J3 angle before J3 resets.
% Limit negative elbow travel to retain the upper-arm clearance check.
poses=[ 85 -55  55  85 54
         0   0   0   0  0
       -85  25 -23 -85 54
         0   0   0   0  0];
dt=0.02;
V=[65 45 50 75 65]; A=[130 90 100 150 130];
Q=zeros(1,5);
schedule=zeros(5*size(poses,1),6);
for pass=1:size(poses,1)
    for j=1:5
        start=Q(end,:);goal=poses(pass,j);delta=goal-start(j);
        assert(delta~=0,'Each axis must have one nonzero move per pass.');
        % Rest-to-rest quintic. Consecutive segments share one timestamp.
        u=(0:48)'/48;trial=repmat(start,49,1);
        trial(:,j)=start(j)+delta*u.^3.*(10-15*u+6*u.^2);
        [n,~,~,jerkMax]=r5_timing(trial,.36,false,dt);
        assert(isfinite(n),'Rejected J%d in pass %d by motion guard.',j,pass);
        u=(1:n)'/n;
        section=repmat(start,n,1);
        section(:,j)=start(j)+delta*u.^3.*(10-15*u+6*u.^2);
        section(end,j)=goal;
        i0=size(Q,1)-1;
        Q=[Q;section]; %#ok<AGROW>
        schedule((pass-1)*5+j,:)=[pass j start(j) goal i0*dt (i0+n)*dt];
    end
end
t=(0:size(Q,1)-1)'*dt;
% Check the changing coordinate, not the nonzero coordinates being held.
change=diff(Q);
assert(all(sum(abs(change)>1e-10,2)==1),'Idle interval or overlapping moves.');
[~,active]=max(abs(change),[],2);
sequence=active([true;diff(active)~=0]);
assert(isequal(sequence,schedule(:,2)) && isequal(Q(1,:),Q(end,:)),...
    'Incorrect joint order or loop discontinuity.');
dq=change/dt;
assert(all(max(abs(dq))<=V+1e-5)&&all(max(abs(diff([dq;dq(1,:)]))/dt)<=A+1e-5),...
    'Trajectory limit exceeded at a segment or cycle boundary.');
[actual,~,rho]=r5_timing(Q,.36,false,dt);
assert(isfinite(actual) && rho>=.01,'Near singularity in sampled cycle.');
assert(all(max(abs(diff([dq;dq(1:2,:)],2))/dt^2)<=jerkMax+1e-5),'Cycle jerk limit exceeded.');
timing=array2table(schedule,'VariableNames',{'Pass','Joint','From_deg','To_deg','Start_s','End_s'});
cmd=zeros(numel(t),7);xyz=zeros(numel(t),3);gap=zeros(numel(t),1);
maxFK=0;maxIK=0;minRatio=Inf;
for i=1:numel(t)
    q=Q(i,1:4);g=Q(i,5);
    [ok,why]=robot_arm_q_ok(q,g);
    assert(ok,'Rejected at %.2f s: %s',t(i),why);
    [T,~,gap(i),cmd(i,:)]=DH_Robot5(Q(i,:));
    xyz(i,:)=T(1:3,4)';
    if r5_hit(Q(i,:),xyz(i,:),[])
        error('ArmJaw:Collision', ...
            'Collision check at %.2f s | J1 %.2f J2 %.2f J3 %.2f J4 %.2f J5 %.2f deg', ...
            t(i),Q(i,1),Q(i,2),Q(i,3),Q(i,4),Q(i,5));
    end
    F=robot_arm_fk_fast(q,g);
    maxFK=max(maxFK,norm(F(1:3,4)-T(1:3,4)));
    if mod(i-1,5)==0 || i==numel(t)
        [qi,ok]=robot_arm_ik(xyz(i,:),q(4),g);
        assert(ok,'IK check failed at %.2f s',t(i));
        maxIK=max(maxIK,max(abs(qi-q)));
        J=robot_arm_jacobian(q,g);
        sv=svd(J(1:3,1:3));minRatio=min(minRatio,sv(end)/sv(1));
    end
end
assert(maxFK<1e-5 && maxIK<1e-4 && all(gap>=0),'Kinematics check failed.');
assert(isequal(cmd(1,:),cmd(end,:)) && all(isfinite(cmd),'all'),'Invalid cycle.');
% ArmJaw imported ordering follows smiData, not the physical J1..J5 order.
names={'Revolute','Revolute1','Revolute2','Revolute3','Revolute4','Prismatic','Prismatic1'};
tags={'J5_gear','J4_roll','J3_elbow','J2_shoulder','J1_base','J5_rackA','J5_rackB'};
load_system(source);
load_system('simulink');load_system('nesl_utility');
seq=sprintf('simulink/Sources/Repeating\nSequence');
src=strcat([m '/Test_'],tags);cv=strcat([m '/PS_'],tags);
exists=false(1,7);
for i=1:7
    exists(i)=getSimulinkBlockHandle(src{i})~=-1;
end
assert(all(exists)||~any(exists),'Incomplete test wiring. Close ArmJaw without saving and retry.');
if ~any(exists)
    assert(strcmp(get_param(m,'Dirty'),'off'),'Save your own ArmJaw changes or reopen the original first.');
end
assignin('base','AJCycleTime',t');
assignin('base','AJCycleSignal',cmd');
assignin('base','AJCycleInfo',struct('t',t,'q',Q,'tcp_mm',xyz,'gap_mm',gap,'period',t(end),'schedule',timing));
if ~any(exists)
    try
        for i=1:7
            joint=[m '/' names{i}];
            set_param(joint,'PositionTargetSpecify','off','VelocityTargetSpecify','off',...
                'TorqueActuationMode','ComputedTorque','MotionActuationMode','InputMotion');
            jp=get_param(joint,'PortHandles');
            assert(numel(jp.LConn)==2,'Unexpected motion port on %s',joint);
            x=55+mod(i-1,4)*330; y=720+floor((i-1)/4)*130;
            s=add_block(seq,src{i},'Position',[x y x+135 y+48]);
            set_param(s,'rep_seq_t','AJCycleTime','rep_seq_y',sprintf('AJCycleSignal(%d,:)',i));
            unit='deg';if i>5,unit='m';end
            c=add_block('nesl_utility/Simulink-PS Converter',cv{i},...
                'Unit',unit,'FilteringAndDerivatives','filter','SimscapeFilterOrder','2',...
                'InputFilterTimeConstant','0.006','Position',[x+190 y+11 x+220 y+37]);
            sp=get_param(s,'PortHandles');cp=get_param(c,'PortHandles');
            add_line(m,sp.Outport(1),cp.Inport(1),'autorouting','on');
            add_line(m,cp.RConn(1),jp.LConn(2),'autorouting','on');
        end
    catch problem
        close_system(m,0);rethrow(problem)
    end
end
set_param(m,'StartTime','0','StopTime',num2str(cycles*t(end),15),...
    'SolverType','Variable-step','Solver','ode23t','MaxStep','0.01',...
    'SimMechanicsOpenEditorOnUpdate','on','EnablePacing','on','PacingRate',num2str(speed),...
    'SaveTime','off','SaveOutput','off','SignalLogging','off','SimscapeLogType','none');
fprintf('ArmJaw | period %.2f s | speed %.2fx | FK %.3g mm | IK %.3g deg | min sigma ratio %.4f\n',...
    t(end),speed,maxFK,maxIK,minRatio);
r5_plots(t,Q);
open_system(m);
set_param(m,'SimulationCommand','update');
drawnow
set_param(m,'SimulationCommand','start');
end
