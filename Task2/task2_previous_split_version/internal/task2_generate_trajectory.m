function trajectory = task2_generate_trajectory(cfg)
%TASK2_GENERATE_TRAJECTORY Create a C2-continuous waypoint trajectory.
%
% Each segment is a quintic Hermite polynomial. All moving joints reverse
% direction at q1 and q2, so their waypoint velocity must be zero. Unlike a
% stop-to-stop minimum-jerk segment, the internal waypoint acceleration is
% nonzero and continuous, preventing an unnecessarily flat dwell region.

arguments
    cfg (1,1) struct = task2_config()
end

qWp = cfg.qWaypoints;
if isfield(cfg,'trajectoryProfile') && strcmp(cfg.trajectoryProfile,'septic')
    trajectory=task2_generate_septic(cfg);
    return
end
numberOfSegments = size(qWp,1)-1;
vLimit = deg2rad(cfg.maxVelocityDegPerSec);
aLimit = deg2rad(cfg.maxAccelerationDegPerSec2);

% Exact normalized quintic peaks: max(ds/dtau)=1.875 and
% max(abs(d2s/dtau2))=10/sqrt(3)=5.7735.
peakScaledVelocity = 1.875;
peakScaledAcceleration = 10/sqrt(3);

segmentDurations = zeros(numberOfSegments,1);
for segmentIndex = 1:numberOfSegments
    delta = abs(qWp(segmentIndex+1,:)-qWp(segmentIndex,:));
    durationFromVelocity = max(peakScaledVelocity*delta./vLimit);
    durationFromAcceleration = max(sqrt( ...
        peakScaledAcceleration*delta./aLimit));
    segmentDurations(segmentIndex) = max([ ...
        cfg.minimumSegmentDuration, durationFromVelocity, ...
        durationFromAcceleration]);
    % Align every segment with a grid shared by the offline, CoppeliaSim
    % and hardware command periods. This puts every waypoint exactly on a
    % fixed-rate sample without inserting short irregular intervals.
    segmentDurations(segmentIndex) = cfg.segmentTimeGrid*ceil( ...
        segmentDurations(segmentIndex)/cfg.segmentTimeGrid);
end

% Zero velocity is required at the two reversal poses. Estimate continuous
% internal accelerations from the adjacent segment slopes. End acceleration
% remains zero for a gentle start and finish.
waypointVelocities = zeros(size(qWp));
waypointAccelerations = zeros(size(qWp));
for waypointIndex = 2:size(qWp,1)-1
    previousDuration = segmentDurations(waypointIndex-1);
    nextDuration = segmentDurations(waypointIndex);
    previousSlope = (qWp(waypointIndex,:)-qWp(waypointIndex-1,:))/ ...
        previousDuration;
    nextSlope = (qWp(waypointIndex+1,:)-qWp(waypointIndex,:))/ ...
        nextDuration;
    waypointAccelerations(waypointIndex,:) = 2*(nextSlope-previousSlope)/ ...
        (previousDuration+nextDuration);
end

time = [];
q = [];
qd = [];
qdd = [];
segmentId = [];
waypointIndices = zeros(size(qWp,1),1);
waypointIndices(1) = 1;
currentTime = 0;

for segmentIndex = 1:numberOfSegments
    duration = segmentDurations(segmentIndex);
    localTime = (0:cfg.sampleTime:duration).';
    if localTime(end) < duration
        localTime(end+1,1) = duration;
    end
    qSegment = zeros(numel(localTime),size(qWp,2));
    qdSegment = zeros(size(qSegment));
    qddSegment = zeros(size(qSegment));
    coefficientMatrix = [duration^3, duration^4, duration^5; ...
        3*duration^2, 4*duration^3, 5*duration^4; ...
        6*duration, 12*duration^2, 20*duration^3];
    for jointIndex = 1:size(qWp,2)
        c0 = qWp(segmentIndex,jointIndex);
        c1 = waypointVelocities(segmentIndex,jointIndex);
        c2 = waypointAccelerations(segmentIndex,jointIndex)/2;
        rightHandSide = [ ...
            qWp(segmentIndex+1,jointIndex)-c0-c1*duration-c2*duration^2; ...
            waypointVelocities(segmentIndex+1,jointIndex)-c1-2*c2*duration; ...
            waypointAccelerations(segmentIndex+1,jointIndex)-2*c2];
        higherCoefficients = coefficientMatrix\rightHandSide;
        coefficients = [c0;c1;c2;higherCoefficients];
        t = localTime;
        qSegment(:,jointIndex) = coefficients(1)+coefficients(2)*t+ ...
            coefficients(3)*t.^2+coefficients(4)*t.^3+ ...
            coefficients(5)*t.^4+coefficients(6)*t.^5;
        qdSegment(:,jointIndex) = coefficients(2)+2*coefficients(3)*t+ ...
            3*coefficients(4)*t.^2+4*coefficients(5)*t.^3+ ...
            5*coefficients(6)*t.^4;
        qddSegment(:,jointIndex) = 2*coefficients(3)+ ...
            6*coefficients(4)*t+12*coefficients(5)*t.^2+ ...
            20*coefficients(6)*t.^3;
    end

    if segmentIndex > 1
        localTime = localTime(2:end);
        qSegment = qSegment(2:end,:);
        qdSegment = qdSegment(2:end,:);
        qddSegment = qddSegment(2:end,:);
    end

    time = [time; currentTime+localTime]; %#ok<AGROW>
    q = [q; qSegment]; %#ok<AGROW>
    qd = [qd; qdSegment]; %#ok<AGROW>
    qdd = [qdd; qddSegment]; %#ok<AGROW>
    segmentId = [segmentId; repmat(segmentIndex,numel(localTime),1)]; %#ok<AGROW>
    currentTime = currentTime+duration;
    waypointIndices(segmentIndex+1) = size(q,1);
end

lower = cfg.jointLimits(:,1).';
upper = cfg.jointLimits(:,2).';
assert(all(q >= lower-1e-12,'all') && all(q <= upper+1e-12,'all'), ...
    'Task2:JointLimit','The generated trajectory violates a joint limit.');
assert(all(max(abs(qd),[],1) <= vLimit+1e-10), ...
    'Task2:VelocityLimit','The generated trajectory violates a velocity limit.');
assert(all(max(abs(qdd),[],1) <= aLimit+1e-10), ...
    'Task2:AccelerationLimit', ...
    'The generated trajectory violates an acceleration limit.');
assert(max(abs(q(waypointIndices,:)-qWp),[],'all') < 1e-10, ...
    'Task2:Waypoint','A waypoint was not reproduced exactly.');
assert(max(abs(qd(waypointIndices,:)),[],'all') < 1e-10, ...
    'Task2:WaypointVelocity','Waypoint velocity is not zero.');
assert(max(abs(qdd(waypointIndices,:)-waypointAccelerations),[],'all') < 1e-9, ...
    'Task2:WaypointAcceleration', ...
    'Waypoint acceleration is not continuous or does not match the design.');

trajectory = struct();
trajectory.time = time;
trajectory.q = q;
trajectory.qd = qd;
trajectory.qdd = qdd;
trajectory.segmentId = segmentId;
trajectory.segmentDurations = segmentDurations;
trajectory.waypointIndices = waypointIndices;
trajectory.waypointTimes = time(waypointIndices);
trajectory.qWaypoints = qWp;
trajectory.qWaypointsDeg = cfg.qWaypointsDeg;
trajectory.waypointNames = cfg.waypointNames;
trajectory.waypointVelocities = waypointVelocities;
trajectory.waypointAccelerations = waypointAccelerations;
trajectory.sampleTime = cfg.sampleTime;
trajectory.maxVelocityDegPerSec = cfg.maxVelocityDegPerSec;
trajectory.maxAccelerationDegPerSec2 = cfg.maxAccelerationDegPerSec2;
end
