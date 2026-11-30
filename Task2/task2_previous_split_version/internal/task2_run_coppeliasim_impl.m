function task2_run_coppeliasim_impl()
% Task II CoppeliaSim execution and validation
% Open the supplied "Mirobot joint space control.ttt" scene first. This
% script disables the legacy COM-port bridge before starting simulation.
clc; close all;

cfg = task2_config();
designTrajectory = task2_generate_trajectory(cfg);
trajectory = resampleForCoppelia(designTrajectory,cfg.coppeliaCommandPeriod);
assert(isfolder(cfg.remoteApiFolder),'Task2:RemoteAPI', ...
    'Remote API folder not found: %s',cfg.remoteApiFolder);
addpath(cfg.remoteApiFolder);

try
    connectionProbe = tcpclient('127.0.0.1',cfg.remoteApiPort,'Timeout',5);
    clear connectionProbe
catch
    error('Task2:CoppeliaConnection', ...
        'CoppeliaSim is not reachable on port %d.',cfg.remoteApiPort);
end

client = RemoteAPIClient();
sim = client.require('sim');
jointPaths = compose('/Mirobot/joint%d',1:6);
jointHandles = zeros(1,6);
for jointIndex = 1:6
    jointHandles(jointIndex) = sim.getObject(char(jointPaths(jointIndex)));
end
baseHandle = sim.getObject('/Mirobot');
tipHandle = sim.getObject(char(cfg.validationFramePath));

stopSimulationAndWait(sim);
disableLegacyHardwareBridge(sim,baseHandle);

qOriginalSim = zeros(1,6);
for jointIndex = 1:6
    qOriginalSim(jointIndex) = sim.getJointPosition(jointHandles(jointIndex));
end
cleanup = onCleanup(@() restoreAndStop(sim,client,jointHandles,qOriginalSim));

% The official tutorial sends joint angles directly to joint1...joint6.
% The assessed q0/q1/q2 values use that same convention.
qCommandSim = trajectory.q;
for jointIndex = 1:6
    sim.setJointPosition(jointHandles(jointIndex),qCommandSim(1,jointIndex));
    sim.setJointTargetPosition(jointHandles(jointIndex),qCommandSim(1,jointIndex));
end

client.setStepping(true);
sim.startSimulation();
waitForSimulationStart(sim);
settleAtInitialPoseStepped(client,sim,jointHandles,qCommandSim(1,:), ...
    cfg.coppeliaMotionLimits,8,0.2);

numberOfSamples = size(qCommandSim,1);
qActualSim = zeros(numberOfSamples,6);
qdActualSim = zeros(numberOfSamples,6);
tipPositions = zeros(numberOfSamples,3);
timeMeasured = trajectory.time;
wallTimer = tic;

for sampleIndex = 1:numberOfSamples
    targetIndex = min(sampleIndex+1,numberOfSamples);
    for jointIndex = 1:6
        sim.setJointTargetPosition(jointHandles(jointIndex), ...
            qCommandSim(targetIndex,jointIndex),cfg.coppeliaMotionLimits);
    end
    % One command sample equals one fixed 0.05 s CoppeliaSim step. MATLAB
    % communication and graphics latency can slow wall-clock execution but
    % cannot distort the simulated time base or command spacing.
    if sampleIndex > 1
        client.step(true);
    end
    for jointIndex = 1:6
        qActualSim(sampleIndex,jointIndex) = ...
            sim.getJointPosition(jointHandles(jointIndex));
        qdActualSim(sampleIndex,jointIndex) = ...
            sim.getJointVelocity(jointHandles(jointIndex));
    end
    pose = numericRow(sim.getObjectPose(tipHandle,baseHandle));
    tipPositions(sampleIndex,:) = pose(1:3);
end
wallExecutionSeconds = toc(wallTimer);

qActual = qActualSim;
qdActual = qdActualSim;

results = trajectory;
results.time = timeMeasured;
results.qCommand = trajectory.q;
results.q = qActual;
% The required smooth speed plot uses the analytical commanded velocity.
% Direct CoppeliaSim velocity feedback remains available separately for
% validation without differentiating quantised position samples.
results.qd = trajectory.qd;
results.qdActual = qdActual;
results.velocitySource = "analytical commanded velocity";
results.controlMode = "fixed-step kinematic motion-profile control";
results.targetLeadSamples = 1;
results.tipPositions = tipPositions;
results.waypointTimes = trajectory.waypointTimes;
results.waypointIndices = trajectory.waypointIndices;
results.wallExecutionSeconds = wallExecutionSeconds;

commandError = atan2(sin(qActual-trajectory.q),cos(qActual-trajectory.q));
results.maxTrackingErrorDeg = max(abs(rad2deg(commandError)),[],1);
results.rmsTrackingErrorDeg = sqrt(mean(rad2deg(commandError).^2,1));
fprintf('\nCoppeliaSim tracking before acceptance check.\n');
fprintf('Maximum tracking errors [deg]: %s\n', ...
    mat2str(results.maxTrackingErrorDeg,4));
fprintf('RMS tracking errors [deg]: %s\n', ...
    mat2str(results.rmsTrackingErrorDeg,4));
assert(all(results.maxTrackingErrorDeg < cfg.coppeliaTrackingToleranceDeg), ...
    'Task2:TrackingError', ...
    'At least one CoppeliaSim joint exceeded %.2f deg tracking error.', ...
    cfg.coppeliaTrackingToleranceDeg);

task2_plot_results(results,cfg,"task2_coppeliasim");

if ~isfolder(cfg.evidenceDir)
    mkdir(cfg.evidenceDir);
end
validationTable = table(timeMeasured,trajectory.segmentId, ...
    rad2deg(trajectory.q(:,1)),rad2deg(trajectory.q(:,2)), ...
    rad2deg(trajectory.q(:,3)),rad2deg(trajectory.q(:,4)), ...
    rad2deg(trajectory.q(:,5)),rad2deg(trajectory.q(:,6)), ...
    rad2deg(qActual(:,1)),rad2deg(qActual(:,2)),rad2deg(qActual(:,3)), ...
    rad2deg(qActual(:,4)),rad2deg(qActual(:,5)),rad2deg(qActual(:,6)), ...
    rad2deg(trajectory.qd(:,1)),rad2deg(trajectory.qd(:,2)), ...
    rad2deg(trajectory.qd(:,3)),rad2deg(trajectory.qd(:,4)), ...
    rad2deg(trajectory.qd(:,5)),rad2deg(trajectory.qd(:,6)), ...
    rad2deg(qdActual(:,1)),rad2deg(qdActual(:,2)), ...
    rad2deg(qdActual(:,3)),rad2deg(qdActual(:,4)), ...
    rad2deg(qdActual(:,5)),rad2deg(qdActual(:,6)), ...
    1000*tipPositions(:,1),1000*tipPositions(:,2),1000*tipPositions(:,3), ...
    'VariableNames',{'Time_s','Segment','Command_J1_deg','Command_J2_deg', ...
    'Command_J3_deg','Command_J4_deg','Command_J5_deg','Command_J6_deg', ...
    'Actual_J1_deg','Actual_J2_deg','Actual_J3_deg','Actual_J4_deg', ...
    'Actual_J5_deg','Actual_J6_deg', ...
    'CommandVelocity_J1_deg_s','CommandVelocity_J2_deg_s', ...
    'CommandVelocity_J3_deg_s','CommandVelocity_J4_deg_s', ...
    'CommandVelocity_J5_deg_s','CommandVelocity_J6_deg_s', ...
    'ActualVelocity_J1_deg_s','ActualVelocity_J2_deg_s', ...
    'ActualVelocity_J3_deg_s','ActualVelocity_J4_deg_s', ...
    'ActualVelocity_J5_deg_s','ActualVelocity_J6_deg_s', ...
    'Tip_X_mm','Tip_Y_mm','Tip_Z_mm'});
writetable(validationTable,fullfile(cfg.evidenceDir, ...
    'task2_coppeliasim_validation.csv'));
save(fullfile(cfg.evidenceDir,'task2_coppeliasim_results.mat'), ...
    'results','cfg');

fprintf('\nCoppeliaSim Task II run completed.\n');
fprintf('Simulated trajectory time: %.2f s; wall-clock execution: %.2f s.\n', ...
    trajectory.time(end),wallExecutionSeconds);

end

function disableLegacyHardwareBridge(sim,baseHandle)
scriptHandle = sim.getScriptAssociatedWithObject(baseHandle);
if scriptHandle < 0
    return
end
scriptText = sim.getScriptStringParam(scriptHandle,sim.scriptstringparam_text);
if contains(string(scriptText),'sim.serialOpen')
    sim.setObjectInt32Param(scriptHandle,sim.scriptintparam_enabled,0);
    fprintf('Disabled the legacy COM-port bridge for this session.\n');
end
end

function stopSimulationAndWait(sim)
if sim.getSimulationState() == sim.simulation_stopped
    return
end
sim.stopSimulation();
timer = tic;
while sim.getSimulationState() ~= sim.simulation_stopped
    if toc(timer) > 5
        error('Task2:CoppeliaStop','Simulation did not stop within 5 s.');
    end
    pause(0.05);
end
end

function waitForSimulationStart(sim)
timer = tic;
while sim.getSimulationState() == sim.simulation_stopped
    if toc(timer) > 5
        error('Task2:CoppeliaStart','Simulation did not start within 5 s.');
    end
    pause(0.05);
end
end

function settleAtInitialPoseStepped(client,sim,jointHandles,qTarget, ...
        motionLimits,timeoutSeconds,toleranceDeg)
% Starting this teaching scene resets dynamic joints. Re-establish q0 after
% simulation starts, then advance only fixed steps until it is reached.
simulationStep = sim.getSimulationTimeStep();
maximumSteps = ceil(timeoutSeconds/simulationStep);
for stepIndex = 1:maximumSteps
    for jointIndex = 1:numel(jointHandles)
        if stepIndex == 1
            sim.setJointPosition(jointHandles(jointIndex),qTarget(jointIndex));
        end
        sim.setJointTargetPosition(jointHandles(jointIndex),qTarget(jointIndex), ...
            motionLimits);
    end
    client.step(true);
    qActual = zeros(size(qTarget));
    for jointIndex = 1:numel(jointHandles)
        qActual(jointIndex) = sim.getJointPosition(jointHandles(jointIndex));
    end
    errorWrapped = atan2(sin(qActual-qTarget),cos(qActual-qTarget));
    if max(abs(rad2deg(errorWrapped))) < toleranceDeg
        return
    end
end
error('Task2:InitialPose', ...
    'CoppeliaSim did not settle at q0 within %.1f s.',timeoutSeconds);
end

function restoreAndStop(sim,client,jointHandles,qOriginalSim)
try
    client.setStepping(false);
    stopSimulationAndWait(sim);
    for jointIndex = 1:numel(jointHandles)
        sim.setJointPosition(jointHandles(jointIndex),qOriginalSim(jointIndex));
        sim.setJointTargetPosition(jointHandles(jointIndex), ...
            qOriginalSim(jointIndex));
    end
catch restoreError
    warning(restoreError.identifier,'%s',restoreError.message);
end
end

function row = numericRow(value)
if iscell(value)
    row = cell2mat(value);
else
    row = double(value);
end
row = row(:).';
end

function sampled = resampleForCoppelia(source,commandPeriod)
sampleTimes = (0:commandPeriod:source.time(end)).';
assert(abs(sampleTimes(end)-source.time(end)) < 1e-10, ...
    'Task2:CoppeliaGrid', ...
    'Trajectory duration is not aligned to the CoppeliaSim command period.');
assert(all(abs(source.waypointTimes/commandPeriod- ...
    round(source.waypointTimes/commandPeriod)) < 1e-10), ...
    'Task2:CoppeliaWaypointGrid', ...
    'A waypoint is not aligned to the fixed CoppeliaSim command grid.');
sampled = source;
sampled.time = sampleTimes;
sampled.q = interp1(source.time,source.q,sampleTimes,'pchip');
sampled.qd = interp1(source.time,source.qd,sampleTimes,'pchip');
sampled.qdd = interp1(source.time,source.qdd,sampleTimes,'pchip');
sampled.segmentId = ones(size(sampleTimes));
for segmentIndex = 1:numel(source.segmentDurations)
    inSegment = sampleTimes >= source.waypointTimes(segmentIndex)-1e-12 & ...
        sampleTimes <= source.waypointTimes(segmentIndex+1)+1e-12;
    sampled.segmentId(inSegment) = segmentIndex;
end
sampled.waypointIndices = zeros(size(source.waypointTimes));
for waypointIndex = 1:numel(source.waypointTimes)
    [~,sampled.waypointIndices(waypointIndex)] = min( ...
        abs(sampleTimes-source.waypointTimes(waypointIndex)));
end
sampled.waypointTimes = sampleTimes(sampled.waypointIndices);
sampled.sampleTime = commandPeriod;
end
