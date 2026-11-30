function r=task2_generate_septic(cfg)
% C3 rest-to-rest trajectory. All joints share one scalar law per segment.
% s(u)=35u^4-84u^5+70u^6-20u^7; jerk is zero at both ends.
qWp=cfg.qWaypoints; delta=diff(qWp);
v=deg2rad(cfg.maxVelocityDegPerSec);
a=deg2rad(cfg.maxAccelerationDegPerSec2);
j=deg2rad(cfg.hardwareMaxJerkDegPerSec3);
% Analytic normalized peaks for s', |s''| and |s'''|.
T=max([max(2.1875*abs(delta)./v,[],2), ...
    max(sqrt((84/(5*sqrt(5)))*abs(delta)./a),[],2), ...
    max((52.5*abs(delta)./j).^(1/3),[],2), ...
    repmat(cfg.minimumSegmentDuration,size(delta,1),1)],[],2);
T=ceil(T/cfg.sampleTime)*cfg.sampleTime;
r=struct('time',[],'q',[],'qd',[],'qdd',[],'qddd',[],'segmentId',[]);
idx=1; t0=0;
for k=1:size(delta,1)
    t=linspace(0,T(k),round(T(k)/cfg.sampleTime)+1).';
    if k>1, t=t(2:end); end
    u=t/T(k);
    s=35*u.^4-84*u.^5+70*u.^6-20*u.^7;
    sd=140*u.^3.*(1-u).^3/T(k);
    sdd=420*u.^2.*(1-u).^2.*(1-2*u)/T(k)^2;
    sddd=840*u.*(1-u).*(1-5*u+5*u.^2)/T(k)^3;
    r.time=[r.time;t0+t];
    r.q=[r.q;qWp(k,:)+s.*delta(k,:)];
    r.qd=[r.qd;sd.*delta(k,:)];
    r.qdd=[r.qdd;sdd.*delta(k,:)];
    r.qddd=[r.qddd;sddd.*delta(k,:)];
    r.segmentId=[r.segmentId;repmat(k,numel(t),1)];
    idx(end+1)=numel(r.time); %#ok<AGROW>
    t0=t0+T(k);
end
r.segmentDurations=T; r.waypointIndices=idx(:);
r.waypointTimes=r.time(idx); r.qWaypoints=qWp;
r.qWaypointsDeg=cfg.qWaypointsDeg; r.waypointNames=cfg.waypointNames;
r.waypointVelocities=zeros(size(qWp)); r.waypointAccelerations=zeros(size(qWp));
r.sampleTime=cfg.sampleTime;
r.maxVelocityDegPerSec=cfg.maxVelocityDegPerSec;
r.maxAccelerationDegPerSec2=cfg.maxAccelerationDegPerSec2;
r.profile="septic C3";
assert(all(r.q>=cfg.jointLimits(:,1).'-1e-10 & ...
    r.q<=cfg.jointLimits(:,2).'+1e-10,'all'),'Task2:JointLimit','Joint limit exceeded.');
assert(all(max(abs(r.qd))<=v+1e-10),'Task2:VelocityLimit','Velocity exceeded.');
assert(all(max(abs(r.qdd))<=a+1e-10),'Task2:AccelerationLimit','Acceleration exceeded.');
assert(all(max(abs(r.qddd))<=j+1e-10),'Task2:JerkLimit','Jerk exceeded.');
end
