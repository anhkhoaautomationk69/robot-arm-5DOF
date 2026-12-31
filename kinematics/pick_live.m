% Run pick_live from the folder containing the STEP files (MATLAB R2025a).
% Offline, no COM port. Re-run to regenerate the joint and payload signals.
cd(fileparts(mfilename('fullpath')));
if bdIsLoaded('ArmPickLive') && ~strcmp(get_param('ArmPickLive','SimulationStatus'),'stopped')
    error('ArmPickLive is active. Stop the current simulation first.');
end
[liveData,liveEnd,livePlan]=arm_live_path();
assignin('base','liveData',liveData);
assignin('base','liveEnd',liveEnd);
load_system('ArmPickLive');
set_param('ArmPickLive','EnablePacing','on','PacingRate','1');
fprintf('ArmPickLive | MoveJ - MoveL - grasp - lift - blend - place - release - Home | %.2f s\n',liveEnd);
if usejava('desktop')
    open_system('ArmPickLive');
    set_param('ArmPickLive','SimMechanicsOpenEditorOnUpdate','on');
    set_param('ArmPickLive','SimulationCommand','update');
    drawnow
    set_param('ArmPickLive','SimulationCommand','start');
else
    optsLive=Simulink.SimulationInput('ArmPickLive');
    optsLive=optsLive.setModelParameter('SimMechanicsOpenEditorOnUpdate','off','SimscapeLogType','all','SimscapeLogName','liveLog');
    resultLive=sim(optsLive);
end
