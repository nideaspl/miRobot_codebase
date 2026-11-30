function cfg = task2_config()
%TASK2_CONFIG Group 11 Task II settings in the physical Mirobot convention.

% Joint order is [J1 J2 J3 J4 J5 J6]. Angles are radians internally.
cfg.qWaypointsDeg = [ ...
     45,   0, -45,  30, 0, 0; ... % q0
     60,  45,  30, -45, 0, 0; ... % q1
    -36, -30,   0,   0, 0, 0; ... % q2
     45,   0, -45,  30, 0, 0];    % q0
cfg.qWaypoints = deg2rad(cfg.qWaypointsDeg);
cfg.waypointNames = ["q_0","q_1","q_2","q_0"];

% Conservative limits used to size each quintic segment. These are motion
% design limits, not manufacturer torque ratings. Low acceleration reduces
% inertial torque and vibration when inertial parameters are unavailable.
cfg.maxVelocityDegPerSec = [25, 25, 25, 30, 30, 35];
cfg.maxAccelerationDegPerSec2 = [40, 40, 40, 50, 50, 60];
cfg.minimumSegmentDuration = 4.0;
cfg.sampleTime = 0.02;
cfg.coppeliaCommandPeriod = 0.05;
cfg.segmentTimeGrid = 0.10; % common grid for 0.02, 0.05 and waypoint times
cfg.coppeliaMotionLimits = deg2rad([120, 720, 5000]); % vel, accel, jerk
cfg.coppeliaTrackingToleranceDeg = 0.25;
cfg.livePlotStride = 5;

% Real-Mirobot interface settings. Preparation never opens this port; the
% operator-gated execution script uses these values only after confirmation.
cfg.hardwareComPortNumber = 8;
cfg.hardwareTrajectoryProfile = "septic"; % zero endpoint velocity/acceleration/jerk
cfg.hardwareMaxJerkDegPerSec3 = [60,60,60,75,75,90];
cfg.hardwareMinJointFeedRate = 0.01; % positive F resolution; do not force F20 near rest
cfg.hardwareMaxJointFeedRate = 900; % deg/min; 15 deg/s hardware trajectory cap
cfg.hardwareMaxCommandStepDeg = 0.75;
cfg.hardwareCommandPeriod = 0.10; % old ACK P95=94 ms: start with a 100 ms budget
cfg.hardwareMaxVelocityDegPerSec = [6, 6, 6, 7.5, 7.5, 9];
cfg.hardwareMaxAccelerationDegPerSec2 = [25, 25, 25, 30, 30, 35];
cfg.hardwareHomingTimeout = 20; % seconds
cfg.hardwareAckTimeout = 2; % seconds per controller queue acknowledgement
cfg.hardwareMoveTimeout = 20; % seconds for q0/queue completion margin
cfg.hardwareNativeFeed = 300; % controller F units; NOT a calibrated measured speed
cfg.hardwareNativeTimeout = 120; % per long move
cfg.hardwareStatusPeriod = 0.20; % controller-status logging at at most 5 Hz
cfg.hardwareArrivalToleranceDeg = 0.5;

% Safety pre-check limits carried over from the Task I teaching setup.
% Confirm them against the exact teaching robot before hardware execution.
cfg.jointLimitsDeg = [ ...
   -110,  160; ...
    -35,   70; ...
   -120,   60; ...
   -180,  180; ...
   -200,   30; ...
   -360,  360];
cfg.jointLimits = deg2rad(cfg.jointLimitsDeg);

% The assessed vectors use the physical Mirobot/controller convention.
% Send them directly to both CoppeliaSim and Mirobot. No sign conversion is
% permitted in a control path.
cfg.validationFramePath = "/Mirobot/Mirobot_link7";
cfg.remoteApiPort = 23000;

task2Dir = fileparts(mfilename('fullpath'));
cfg.task2Dir = task2Dir;
cfg.evidenceDir = fullfile(task2Dir,'evidence');
cfg.task1Dir = fullfile(fileparts(task2Dir),'Task1');
cfg.remoteApiFolder = fullfile('F:','MRes','SURG70001','Example code', ...
    'Example code','Joint control for CoppeliaSim', ...
    'Example joint control for CoppeliaSim');
cfg.mirobotApiFolder = fullfile('F:','MRes','SURG70001','Example code', ...
    'Example code','Example code for testing Mirobot_MATLAB', ...
    'Example code for WIN 2026','Example code for WIN 2026');
end
