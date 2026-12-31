% MoRobot runs the complete offline suite by default.
% Set runAllRobot5=false before MoRobot to only open the Home model.
cd(fileparts(mfilename('fullpath')));
qRobot5=zeros(1,5);
[T_TCP,DH_mm_deg,gap_mm,cmd5]=DH_Robot5(qRobot5);
assignin('base','cmd5',cmd5);
load_system('ArmPose');
if usejava('desktop'),open_system('ArmPose');end
set_param('ArmPose','SimulationCommand','update');
disp('DH [theta d a alpha]');disp(DH_mm_deg)
disp('TCP [mm]');disp(T_TCP(1:3,4).')
disp('Jaw gap [mm]');disp(gap_mm)
if ~exist('runAllRobot5','var') || runAllRobot5
    robot5Results=evaluate_arm5();
end
