function [cfg,result]=task3_generate_trajectory(continuousW1)
% Sample the waypoint path and solve IK at each Cartesian target.

if nargin==0, continuousW1=false; end
cfg=localConfig();
cfg.continuousW1=continuousW1;
nWaypoints=size(cfg.positions,1); nSegments=nWaypoints-1;
times=[]; positions=[]; waypointIndices=zeros(nWaypoints,1); waypointIndices(1)=1;
lineErrors=zeros(nSegments,1);
% Sample each segment and apply the selected W1 blending.
for segment=1:nSegments
    t=(0:cfg.sampleTime:cfg.segmentDuration).';
    if segment>1, t=t(2:end); end
    throughW1=continuousW1 && (segment==2 || segment==3);
    tau=t/cfg.segmentDuration;
    if throughW1, tau=(segment-2+tau)/2; end
    blend=10*tau.^3-15*tau.^4+6*tau.^5;
    vector=cfg.positions(segment+1,:)-cfg.positions(segment,:);
    if throughW1
        p=pathThroughW1(blend,cfg.positions(2:4,:));
    else
        p=cfg.positions(segment,:)+blend.*vector;
    end
    offsets=p-cfg.positions(segment,:);
    lineErrors(segment)=max(vecnorm(cross(offsets,repmat(vector,size(p,1),1),2),2,2)/norm(vector));
    assert(throughW1 || lineErrors(segment)<1e-12,'Task3:LineGeometry', ...
        'Segment %d is not straight.',segment);
    times=[times;(segment-1)*cfg.segmentDuration+t];
    positions=[positions;p];
    waypointIndices(segment+1)=size(positions,1);
end
% Find an initial IK solution and seed each later sample from the previous joint pose.
q=zeros(size(positions,1),6); info=cell(size(positions,1),1);
seeds=deg2rad([0 0 0 0 0 0;45 0 -45 30 0 0;-45 30 -30 0 0 0;0 45 -60 0 0 0]);
for seed=1:size(seeds,1)
    [candidate,trial]=task3_newton_raphson(positions(1,:),cfg.orientation,seeds(seed,:),cfg);
    if trial.converged, q(1,:)=candidate; info{1}=trial; break; end
end
assert(~isempty(info{1}),'Task3:IK','No IK solution found for P0 with Orientation B.');
for sample=2:size(q,1)
    [q(sample,:),info{sample}]=task3_newton_raphson(positions(sample,:),cfg.orientation,q(sample-1,:),cfg);
    assert(info{sample}.converged,'Task3:IK','IK failed at sample %d.',sample);
end
qd=zeros(size(q));
for joint=1:6, qd(:,joint)=gradient(unwrap(q(:,joint)),times); end
tip=zeros(size(positions));
for sample=1:size(q,1)
    T=task3_fk_jacobian(q(sample,:)); tip(sample,:)=T(1:3,4).';
end
result=struct('time',times,'desiredPositions',positions,'q',q,'qd',qd, ...
    'tipPositions',tip,'waypointIndices',waypointIndices, ...
    'waypointTimes',times(waypointIndices),'waypointNames',cfg.names, ...
    'lineErrors',lineErrors,'ikInfo',{info});
end

% Generate the continuous path through the intermediate waypoint.
function p=pathThroughW1(progress,points)
u=2*progress-1;
midpoint=(points(1,:)+points(3,:))/2;
halfChord=(points(3,:)-points(1,:))/2;
waypointOffset=points(2,:)-midpoint;



width=0.20;
distance=abs(u);
inside=distance<width;
a=distance(inside)/width;
distance(inside)=width*(15*a.^2-10*a.^4+3*a.^6)/8;
p=midpoint+u.*halfChord+(1-distance).*waypointOffset;
end

% Define the task waypoints, limits, and sampling settings.
function cfg=localConfig()
P0=1e-3*[150 200 120]; P1=1e-3*[150 0 330]; P2=1e-3*[150 -200 80];
W1=1e-3*[155 -100 205];
cfg.p1p2Waypoint=W1;
cfg.positions=[P0;P1;W1;P2;P0];
cfg.names=["P_0","P_1","W_1","P_2","P_0"];
assert(norm(cross(W1-P1,P2-P1))/norm(P2-P1)>1e-6, ...
    'Task3:WaypointOffset','W1 must be off the infeasible direct P1-P2 line.');
cfg.sampleTime=0.05; cfg.segmentDuration=8;
cfg.orientation=[1 0 0;0 0 -1;0 1 0];
cfg.positionTolerance=2e-5; cfg.orientationTolerance=2e-4;
cfg.maxIterations=120; cfg.damping=2e-3; cfg.maxStep=deg2rad(5);
cfg.jointLimits=deg2rad([-110 160;-35 70;-120 60;-180 180;-200 30;-360 360]);
cfg.root=fileparts(mfilename('fullpath'));
cfg.evidenceDir=fullfile(cfg.root,'result');
end
