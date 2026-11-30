%% Replot the latest real-Mirobot command log (no hardware access)
clear; clc; close all;

cfg = task2_config();
logFile = fullfile(cfg.evidenceDir,'task2_mirobot_command_log.csv');
assert(isfile(logFile),'Task2:MissingHardwareLog', ...
    'Hardware command log not found: %s',logFile);

hardwareCfg = cfg;
hardwareCfg.sampleTime = cfg.hardwareCommandPeriod;
hardwareCfg.maxVelocityDegPerSec = cfg.hardwareMaxVelocityDegPerSec;
hardwareCfg.maxAccelerationDegPerSec2 = ...
    cfg.hardwareMaxAccelerationDegPerSec2;
runFile=fullfile(cfg.evidenceDir,'task2_mirobot_run.mat');
if isfile(runFile)
    savedRun=load(runFile,'trajectory'); trajectory=savedRun.trajectory;
else
    trajectory = task2_generate_trajectory(hardwareCfg); % legacy quintic CSV
end
commandLog = readtable(logFile);

jointColumns = compose('J%d_deg',1:6);
assert(height(commandLog)==numel(trajectory.time), ...
    'Task2:HardwareLogLength', ...
    'The command log and planned trajectory have different sample counts.');

results = trajectory;
results.time = commandLog.PlannedTime_s;
results.q = deg2rad(commandLog{:,jointColumns});
% Mirobot receives position targets only. The smooth velocity evidence is
% the analytical derivative of the quintic law that generated each target.
results.qd = trajectory.qd;
results.tipPositions = task2_compute_tip_trajectory(results.q,cfg);
results.positionSource = "planned targets; transmission flags in CSV";
results.velocitySource = ...
    "analytical planned velocity; NOT measured motion";
for waypointIndex = 1:numel(trajectory.waypointTimes)
    [~,results.waypointIndices(waypointIndex)] = min( ...
        abs(commandLog.PlannedTime_s-trajectory.waypointTimes(waypointIndex)));
end
results.waypointTimes = results.time(results.waypointIndices);

task2_plot_results(results,cfg,"task2_mirobot_commanded");
disp('Replotted the latest Mirobot command log without accessing hardware.');
