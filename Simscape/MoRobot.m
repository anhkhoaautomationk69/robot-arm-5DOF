% Run from this folder in MATLAB R2025a. Offline only.
cd(fileparts(mfilename('fullpath')));
qRobot5 = [0 0 0 0 0]; % base, shoulder, relative elbow, roll, closing (deg)
[T_TCP,DH_mm_deg,gap_mm,cmd5] = DH_Robot5(qRobot5);
assert(gap_mm>=0,'Negative jaw clearance');
load_system('ArmPose');
if usejava('desktop'), open_system('ArmPose'); end
set_param('ArmPose','SimulationCommand','update');
disp('DH [theta d a alpha]'); disp(DH_mm_deg)
disp('TCP [mm]'); disp(T_TCP(1:3,4).')
disp('Jaw gap [mm]'); disp(gap_mm)

