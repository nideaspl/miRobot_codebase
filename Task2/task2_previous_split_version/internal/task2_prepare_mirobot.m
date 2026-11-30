%% Task II real-Mirobot preparation (guaranteed no robot motion)
% This script performs only local checks and plotting. It never opens a
% serial port and never sends a command to the Mirobot.
clear; clc; close all;

cfg=task2_config();
hardwareCfg=cfg;
hardwareCfg.trajectoryProfile=cfg.hardwareTrajectoryProfile;
hardwareCfg.sampleTime=cfg.hardwareCommandPeriod;
hardwareCfg.maxVelocityDegPerSec=cfg.hardwareMaxVelocityDegPerSec;
hardwareCfg.maxAccelerationDegPerSec2=cfg.hardwareMaxAccelerationDegPerSec2;
trajectory=task2_generate_trajectory(hardwareCfg);
q=trajectory.q; qd=trajectory.qd; qdd=trajectory.qdd;

assert(isfolder(cfg.mirobotApiFolder),'Task2:MirobotAPI', ...
    'Mirobot MATLAB API folder not found: %s',cfg.mirobotApiFolder);
assert(exist(fullfile(cfg.mirobotApiFolder,'Mirobot_Matlab.m'),'file')==2, ...
    'Task2:MirobotAPIFile','Mirobot_Matlab.m is missing.');
assert(all(diff(trajectory.time)>0),'Task2:HardwareTimeOrder', ...
    'Hardware command times are not strictly increasing.');
assert(max(abs(diff(trajectory.time)-hardwareCfg.sampleTime))<1e-12, ...
    'Task2:HardwareTimeGrid','Hardware commands are not on the fixed hardware grid.');

maximumStepDeg=max(abs(rad2deg(diff(q))),[],'all');
maximumVelocityDeg=max(abs(rad2deg(qd)),[],1);
maximumAccelerationDeg=max(abs(rad2deg(qdd)),[],1);
assert(maximumStepDeg<=cfg.hardwareMaxCommandStepDeg, ...
    'Task2:HardwareCommandStep', ...
    'Maximum command step %.4f deg exceeds %.4f deg.', ...
    maximumStepDeg,cfg.hardwareMaxCommandStepDeg);

tip=task2_compute_tip_trajectory(q,cfg);
preview=trajectory; preview.tipPositions=tip;
task2_plot_results(preview,cfg,"task2_hardware_preview");

availablePorts=string(serialportlist("available"));
requiredPort=compose("COM%d",cfg.hardwareComPortNumber);
fprintf('\nTASK II HARDWARE PREPARATION ONLY - NO COMMANDS SENT\n');
fprintf('Required COM port: %s\n',requiredPort);
if any(strcmpi(availablePorts,requiredPort))
    fprintf('COM-port status: available\n');
else
    fprintf('COM-port status: NOT FOUND; available ports: %s\n', ...
        strjoin(availablePorts,', '));
end
fprintf('Command rate: %.0f Hz\n',1/hardwareCfg.sampleTime);
fprintf('Planned motion duration: %.2f s\n',trajectory.time(end));
fprintf('Segment durations [s]: %s\n',mat2str(trajectory.segmentDurations.',3));
fprintf('Maximum command step: %.4f deg (limit %.4f deg)\n', ...
    maximumStepDeg,cfg.hardwareMaxCommandStepDeg);
fprintf('Maximum joint velocities [deg/s]: %s\n', ...
    mat2str(maximumVelocityDeg,4));
fprintf('Maximum joint accelerations [deg/s^2]: %s\n', ...
    mat2str(maximumAccelerationDeg,4));
fprintf('Waypoints [deg]:\n'); disp(cfg.qWaypointsDeg);
fprintf(['Preparation checks passed. Inspect the three preview figures. ' ...
    'No serial connection was opened and the robot did not move.\n']);
