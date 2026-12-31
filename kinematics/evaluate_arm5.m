function out=evaluate_arm5()
% Offline only. PS Constant inputs define independent static pose trials.
root=fileparts(mfilename('fullpath'));
folder=fullfile(root,'Robot5_Evaluation','Robot5_Evaluation');
if ~isfile(fullfile(folder,'run_robot5_evaluation.m'))
    folder=fileparts(folder);
end
assert(isfile(fullfile(folder,'run_robot5_evaluation.m')),'Missing Robot5_Evaluation folder');
prev=path;seed=rng;restore=onCleanup(@()restoreState(prev,seed));
addpath(folder,'-begin');
disp('Running MATLAB and offline Vision checks...');
out=run_robot5_evaluation(true);
metrics=readtable(fullfile(out,'metrics.csv'),'TextType','string');
try
    test_robot5();
    regression=true;
catch problem
    regression=false;
    writelines(string(getReport(problem,'extended','hyperlinks','off')),fullfile(out,'regression_error.txt'));
end
data=load(fullfile(out,'motion.mat'),'P');P=data.P;
idx=[1 find(diff(P.stage)>0)' size(P.Q,1)];
q=[P.Q(idx,:);0 0 0 -30 0;0 0 0 30 0];
label=["Home";"Above pick";"Pick";"Close";"Lift";"Transfer";"Place";"Open";"Retract";"Return";"Roll -30";"Roll +30"];
n=size(q,1);cmd=zeros(n,7);tcp=zeros(n,3);gap=zeros(n,1);
passed=false(n,1);reason=strings(n,1);
for i=1:n
    [T,~,gap(i),cmd(i,:)]=DH_Robot5(q(i,:));tcp(i,:)=T(1:3,4)';
    try
        fprintf('Simscape %d/%d  %s\n',i,n,label(i));
        in=Simulink.SimulationInput('ArmPose');
        in=in.setVariable('cmd5',cmd(i,:));
        in=in.setModelParameter('StopTime','0.04','ReturnWorkspaceOutputs','on');
        result=sim(in);
        assert(isempty(result.ErrorMessage),'%s',result.ErrorMessage);
        passed(i)=true;
    catch problem
        reason(i)=string(problem.message);
        disp(reason(i));
    end
end
writetable(table(label,q,cmd,tcp,gap,passed,reason),fullfile(out,'simscape_poses.csv'));
% Full MATLAB trajectory, individual static trial results, and conditioning.
count=size(P.Q,1);rate=zeros(count,1);manip=rate;span=rate;commands=zeros(count,7);
for j=1:count
    J=robot_arm_jacobian(P.Q(j,1:4),P.Q(j,5));
    sigma=svd(J(1:3,1:3));
    rate(j)=sigma(end)/sigma(1);manip(j)=prod(sigma);
    [~,~,span(j),commands(j,:)]=DH_Robot5(P.Q(j,:));
end
writetable(table(P.t,commands,span,rate,manip,'VariableNames',{'time_s','cmd5','gap_mm','sigmaRatio','manip_mm3'}),fullfile(out,'command_trace.csv'));
set_param('ArmPose','SimulationCommand','update');
vision=strtrim(string(fileread(fullfile(out,'vision_status.txt'))));
ok=logical(metrics.Pass);
summary=[compose("MATLAB + Vision: %d/%d checks passed",sum(ok),height(metrics));"Vision: "+vision;...
    compose("Regression test_robot5: %d",regression);compose("Simscape static poses completed: %d/%d",sum(passed),n);...
    compose("Planned cycle: %.2f s",P.cost);compose("Minimum sigma ratio: %.5f",min(rate));...
    "Static simulations check model execution only. TCP and jaw gap are DH predictions, not sensor readings."];
disp(summary);writelines(summary,fullfile(out,'summary.txt'));disp(out);
if ~all(ok)||~all(passed)||~regression||vision~="COMPLETED",warning('Incomplete or failed checks. See results folder.');end
end
function restoreState(prev,seed)
path(prev);rng(seed);
end
