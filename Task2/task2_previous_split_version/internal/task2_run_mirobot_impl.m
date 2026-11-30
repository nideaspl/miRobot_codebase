function task2_run_mirobot_impl(mode)
% Task II real-Mirobot execution (operator-gated)
% Called by run_task2. Hardware is accessed only after operator confirmation.
if nargin==0, mode="native"; end
clc; close all;

assert(any(mode==["native","stream"]),'Task2:HardwareMode','Unknown hardware mode.');
cfg = task2_config();
if mode=="native"
    fprintf('NATIVE COMPARISON: three full joint moves; firmware sets acceleration.\n');
    fprintf('This mode does not execute the septic time law. F=%g (controller units).\n',cfg.hardwareNativeFeed);
end
comPortNumber = cfg.hardwareComPortNumber;
hardwareCfg=cfg;
hardwareCfg.trajectoryProfile=cfg.hardwareTrajectoryProfile;
hardwareCfg.sampleTime=cfg.hardwareCommandPeriod;
hardwareCfg.maxVelocityDegPerSec=cfg.hardwareMaxVelocityDegPerSec;
hardwareCfg.maxAccelerationDegPerSec2=cfg.hardwareMaxAccelerationDegPerSec2;
trajectory = task2_generate_trajectory(hardwareCfg);
commandPlan=task2_encode_hardware(trajectory,cfg);
hardwareCommandPeriod = hardwareCfg.sampleTime;

% Evaluate the C3 septic law directly on the hardware planning grid.
% Physical execution timing remains subject to the controller firmware.
hardwareTimes = trajectory.time;
qHardware = trajectory.q;
qdHardware = trajectory.qd;
qddHardware = trajectory.qdd;
tipHardware = task2_compute_tip_trajectory(qHardware,cfg);

assert(all(diff(hardwareTimes) > 0) && ...
    max(abs(diff(hardwareTimes)-hardwareCommandPeriod)) < 1e-12, ...
    'Task2:HardwareTimeGrid','Hardware samples are not on the fixed hardware grid.');
assert(max(abs(qHardware(trajectory.waypointIndices,:)- ...
    trajectory.qWaypoints),[],'all') < 1e-10, ...
    'Task2:HardwareWaypoint','Hardware command stream misses a waypoint.');
assert(max(abs(qdHardware(trajectory.waypointIndices,:)),[],'all') < 1e-10, ...
    'Task2:HardwareWaypointVelocity', ...
    'Waypoint velocity is not zero for the required reversal.');
assert(max(abs(qddHardware(trajectory.waypointIndices,:)- ...
    trajectory.waypointAccelerations),[],'all') < 1e-9, ...
    'Task2:HardwareAccelerationContinuity', ...
    'Hardware command acceleration is not continuous at a waypoint.');

maximumCommandStepDeg = max(abs(rad2deg(diff(qHardware))),[],'all');
fprintf('Maximum %.0f Hz joint command step: %.4f deg\n', ...
    1/hardwareCommandPeriod,maximumCommandStepDeg);

assert(maximumCommandStepDeg<=cfg.hardwareMaxCommandStepDeg, ...
    'Task2:HardwareCommandStep', ...
    'Maximum command step %.4f deg exceeds the %.4f deg hardware limit.', ...
    maximumCommandStepDeg,cfg.hardwareMaxCommandStepDeg);

availablePorts=string(serialportlist("available"));
requiredPort=compose("COM%d",comPortNumber);
assert(any(strcmpi(availablePorts,requiredPort)), ...
    'Task2:SerialPortUnavailable', ...
    'Required port %s is unavailable. Available ports: %s', ...
    requiredPort,strjoin(availablePorts,', '));

assert(isfolder(cfg.mirobotApiFolder),'Task2:MirobotAPI', ...
    'Mirobot API folder not found: %s',cfg.mirobotApiFolder);
addpath(cfg.mirobotApiFolder);

answer = input(['Confirm: robot powered, workspace clear, COM port correct, ' ...
    'emergency stop accessible, and automatic homing permitted? Type YES: '],'s');
assert(strcmp(answer,'YES'),'Task2:OperatorCancelled', ...
    'Hardware execution cancelled by the operator.');

robotApi = Mirobot_Matlab;
serialDevice = robotApi.Mirobotconnect(comPortNumber);
configureTerminator(serialDevice,'LF');
serialCleanup = onCleanup(@() clearSerialDevice(serialDevice));

try
% Homing is explicit; go_to_zero alone is not the Mirobot homing command.
disp('Homing Mirobot...');
homeFeedback=homeAndWait(serialDevice,cfg.hardwareHomingTimeout);
fprintf('Homing completed. Controller feedback: %s\n',homeFeedback);

% Establish the prescribed initial pose before starting the buffered motion.
% This move is deliberately excluded from the q0 -> q1 -> q2 -> q0 log.
q0Deg = cfg.qWaypointsDeg(1,:);
disp('Moving from the homed pose to the prescribed q0...');
streamAxisTarget(serialDevice,q0Deg,300);
waitForOk(serialDevice,cfg.hardwareAckTimeout,0);
waitForIdle(serialDevice,cfg.hardwareMoveTimeout);

if mode=="native"
    task2_native_sequence(serialDevice,cfg);
    clear serialCleanup serialDevice
    return
end

fprintf(['Buffering q0 -> q1 -> q2 -> q0 targets at a nominal %.0f Hz ' ...
    'trajectory resolution...\n'], ...
    1/hardwareCommandPeriod);
commandAcceptedTimes = nan(size(hardwareTimes));
segmentFeedRates = nan(size(hardwareTimes));
commandAcceptedTimes(1)=0;
segmentFeedRates(1)=0;
flush(serialDevice,'input');
timing=task2_stream_commands(commandPlan,cfg, ...
    @(bytes) write(serialDevice,bytes,'uint8'), ...
    @(index) task2_wait_ack(serialDevice,cfg.hardwareAckTimeout,index));
commandAcceptedTimes(commandPlan.indices)=timing.accepted;
segmentFeedRates(commandPlan.indices)=commandPlan.feed;
if ~isfolder(cfg.evidenceDir), mkdir(cfg.evidenceDir); end
timingLog=table(commandPlan.indices,timing.sent,timing.accepted, ...
    timing.writeDuration,timing.ackDuration,timing.overrun,commandPlan.duration, ...
    'VariableNames',{'Sample','Sent_s','Acknowledged_s','Write_s','AckWait_s', ...
    'Overrun_s','PlannedSegment_s'});
writetable(timingLog,fullfile(cfg.evidenceDir,'task2_transport_timing.csv'));
completionFeedback=waitForIdle(serialDevice, ...
    sum(trajectory.segmentDurations)+cfg.hardwareMoveTimeout);
disp('Task II hardware command sequence completed at q0.');

acceptanceIntervals=nan(size(hardwareTimes));
acceptanceIntervals(commandPlan.indices)=diff([0;commandAcceptedTimes(commandPlan.indices)]);
commandWasSent=isfinite(commandAcceptedTimes); commandWasSent(1)=false;
hardwareLog = array2table([hardwareTimes,commandAcceptedTimes, ...
    acceptanceIntervals,segmentFeedRates, ...
    commandPlan.roundedQDeg,commandWasSent],'VariableNames',{'PlannedTime_s', ...
    'CommandAcceptedTime_s','AcceptanceInterval_s','FeedRate_deg_per_min', ...
    'J1_deg','J2_deg','J3_deg','J4_deg', ...
    'J5_deg','J6_deg','CommandWasSent'});
if ~isfolder(cfg.evidenceDir)
    mkdir(cfg.evidenceDir);
end
writetable(hardwareLog,fullfile(cfg.evidenceDir, ...
    'task2_mirobot_command_log.csv'));
save(fullfile(cfg.evidenceDir,'task2_mirobot_run.mat'), ...
    'trajectory','commandPlan','commandAcceptedTimes','completionFeedback','cfg','timing');

% Plot after serial output. An ok timestamp does not establish physical
% execution time or prove queueing. These figures are planned references.
hardwareResults = trajectory;
hardwareResults.time = hardwareTimes;
hardwareResults.q = qHardware;
% F is a segment feed command, not six measured joint velocities.
hardwareResults.qd = qdHardware;
hardwareResults.qdd = qddHardware;
hardwareResults.tipPositions = tipHardware;
hardwareResults.positionSource = "planned targets; see log for transmitted samples";
hardwareResults.velocitySource = ...
    "planned septic velocity; NOT measured motion";
task2_plot_results(hardwareResults,cfg,"task2_mirobot_commanded");

fprintf('Controller accepted all %d moving targets in %.3f s.\n', ...
    numel(commandPlan.indices),commandAcceptedTimes(commandPlan.indices(end)));
fprintf('Final controller state: %s\n',completionFeedback);
fprintf('Transport: max write %.1f ms, max ACK wait %.1f ms, %d overruns.\n', ...
    1000*max(timing.writeDuration),1000*max(timing.ackDuration),nnz(timing.overrun>0));
clear serialCleanup serialDevice
catch runError
    % A script's base-workspace onCleanup otherwise survives a thrown error,
    % leaving COM8 occupied on the next run. Releasing COM is NOT an e-stop.
    clear serialCleanup serialDevice
    rethrow(runError);
end
end

function feedback=homeAndWait(serialDevice,timeoutSeconds)
flush(serialDevice,'input');
write(serialDevice,uint8(sprintf('$h\r\n')),'uint8');
feedback=""; timer=tic;
while toc(timer)<timeoutSeconds
    chunk=readAvailableFeedback(serialDevice);
    if strlength(chunk)>0
        feedback=feedback+chunk;
        if contains(feedback,"Error",'IgnoreCase',true) || ...
                contains(feedback,"ALARM",'IgnoreCase',true)
            error('Task2:HomingFeedback', ...
                'Mirobot reported a homing error: %s',feedback);
        end
        % `ok` confirms receipt; it does not prove that homing has stopped.
        % After the acknowledgement, explicitly query until the controller
        % reports Idle before any q0 command is allowed.
        homingStarted=contains(feedback,"homing",'IgnoreCase',true);
        receivedOk=count(lower(feedback),"ok")>=1;
        if receivedOk && homingStarted
            remainingTimeout=max(1,timeoutSeconds-toc(timer));
            idleFeedback=waitForIdle(serialDevice,remainingTimeout);
            feedback=feedback+idleFeedback;
            write(serialDevice,uint8(sprintf('G01 F2000\r\n')),'uint8');
            waitForOk(serialDevice,2,0);
            return
        end
    end
    pause(0.05);
end
error('Task2:HomingTimeout', ...
    'Homing did not return a homing/Idle confirmation plus ok within %.1f s. Feedback: %s', ...
    timeoutSeconds,feedback);
end

function streamAxisTarget(serialDevice,targetDeg,feedRate)
command = sprintf(['M21G90 G01 X%.4fY%.4fZ%.4fA%.4fB%.4fC%.4f' ...
    'F%.2f\r\n'],targetDeg(1),targetDeg(2),targetDeg(3),targetDeg(4), ...
    targetDeg(5),targetDeg(6),feedRate);
write(serialDevice,uint8(command),'uint8');
end

function feedback=waitForOk(serialDevice,timeoutSeconds,commandIndex)
feedback=""; timer=tic;
while toc(timer)<timeoutSeconds
    chunk=readAvailableFeedback(serialDevice);
    if strlength(chunk)>0
        feedback=feedback+chunk;
        if contains(feedback,"Error",'IgnoreCase',true) || ...
                contains(feedback,"ALARM",'IgnoreCase',true)
            error('Task2:MirobotFeedback', ...
                'Mirobot rejected command %d: %s',commandIndex,feedback);
        end
        if ~isempty(regexp(char(feedback),'(?m)^\s*ok\s*\r?\n','once'))
            return
        end
    end
    pause(0.001);
end
error('Task2:MirobotAckTimeout', ...
    'Command %d did not receive ok within %.2f s. Feedback: %s', ...
    commandIndex,timeoutSeconds,feedback);
end

function feedback=waitForIdle(serialDevice,timeoutSeconds)
feedback=""; timer=tic;
flush(serialDevice,'input');
while toc(timer)<timeoutSeconds
    write(serialDevice,'?',"char");
    pause(0.05);
    chunk=readAvailableFeedback(serialDevice);
    if strlength(chunk)>0
        feedback=chunk;
        if contains(chunk,"Error",'IgnoreCase',true) || ...
                contains(chunk,"ALARM",'IgnoreCase',true)
            error('Task2:MirobotFeedback', ...
                'Mirobot reported an error while waiting for Idle: %s',chunk);
        end
        if contains(chunk,"<Idle",'IgnoreCase',true)
            return
        end
    end
    pause(0.05);
end
error('Task2:MirobotIdleTimeout', ...
    'Mirobot did not report Idle within %.1f s. Last feedback: %s', ...
    timeoutSeconds,feedback);
end

function feedback = readAvailableFeedback(serialDevice)
numberOfBytes = serialDevice.NumBytesAvailable;
if numberOfBytes == 0
    feedback = "";
    return
end
bytes = read(serialDevice,numberOfBytes,"uint8");
feedback = string(char(bytes));
end

function clearSerialDevice(serialDevice)
try
    delete(serialDevice);
catch
end
end
