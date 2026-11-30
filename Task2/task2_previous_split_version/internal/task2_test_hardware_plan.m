function task2_test_hardware_plan()
% Offline regression: no serial access and no robot movement.
c=task2_config(); c.trajectoryProfile=c.hardwareTrajectoryProfile;
c.sampleTime=c.hardwareCommandPeriod;
c.maxVelocityDegPerSec=c.hardwareMaxVelocityDegPerSec;
c.maxAccelerationDegPerSec2=c.hardwareMaxAccelerationDegPerSec2;
r=task2_generate_trajectory(c); p=task2_encode_hardware(r,c);
assert(max(abs(r.q(r.waypointIndices,:)-c.qWaypoints),[],'all')<1e-10);
assert(max(abs([r.qd(r.waypointIndices,:);r.qdd(r.waypointIndices,:); ...
    r.qddd(r.waypointIndices,:)]),[],'all')<1e-9);
assert(max(abs(diff(r.time)-c.sampleTime))<1e-10);
assert(all(any(diff(p.roundedQDeg([1;p.indices],:))~=0,2)));
assert(all(abs(p.roundedQDeg(end,:)-c.qWaypointsDeg(end,:))<1e-9));
% FR5's per-frame slew principle applied without deforming the known path:
% verify rounded target differences against velocity * elapsed plan time.
dq=abs(diff(p.roundedQDeg([1;p.indices],:)));
assert(all(dq<=p.duration.*c.hardwareMaxVelocityDegPerSec+0.00011,'all'));
for k=1:numel(p.commands)
    bytes=p.commands{k}; assert(isequal(bytes(end-1:end),uint8([13 10])));
    assert(numel(regexp(char(bytes),'M21G90 G01','match'))==1);
end
% Changing sampling must not change the continuous law or planned duration
% for these durations (all multiples of 50 ms).
fine=c; fine.sampleTime=0.01; rf=task2_generate_trajectory(fine);
assert(max(abs(rf.segmentDurations-r.segmentDurations))<=c.sampleTime+1e-10);
fprintf('PASS: %d planned samples, %d distinct motion commands, %.2f seconds\n', ...
    numel(r.time),numel(p.indices),r.time(end));
fprintf('Peak velocity [deg/s]: %s\n',mat2str(max(abs(rad2deg(r.qd))),4));
fprintf('Peak acceleration [deg/s2]: %s\n',mat2str(max(abs(rad2deg(r.qdd))),4));
fprintf('Peak jerk [deg/s3]: %s\n',mat2str(max(abs(rad2deg(r.qddd))),4));
fprintf('Feed range: %.2f .. %.2f; skipped rounded duplicate targets: %d\n', ...
    min(p.feed),max(p.feed),numel(r.time)-1-numel(p.indices));
save(fullfile(c.evidenceDir,'task2_septic_offline_validation.mat'),'r','p');
end
