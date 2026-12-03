function logfile = task4_run_mirobot(port)
% Plan, execute, and log the Task 4 sequence on the physical Mirobot.

if nargin < 1
    port = getenv('TASK4_COM_PORT');
end
cfg.port = upper(strtrim(string(port)));
assert(isscalar(cfg.port) && ~ismissing(cfg.port) && ...
    ~isempty(regexp(cfg.port,'^COM[1-9][0-9]*$','once')), ...
    'Task4:COMPort','Specify a Windows COM port, e.g. COM8.');
cfg.baud = 115200;
cfg.root = fileparts(mfilename('fullpath'));
cfg.out = fullfile(cfg.root, 'results');
if ~isfolder(cfg.out)
    mkdir(cfg.out);
end

% Set controller timing, buffer size, and arrival tolerances.
cfg.poll = 0.12;
cfg.approachStablePoll = 0.04;
cfg.arrivalDeg = 0.08;
cfg.stableSamples = 3;
cfg.ackTimeout = 30;
cfg.statusTimeout = 3;
cfg.moveTimeout = 180;
cfg.homingTimeout = 180;
cfg.rxBufferBytes = 120;
cfg.gripWait = 1.2;
cfg.streamStatusPeriod = 0.25;
cfg.streamStatusBlocks = 8;


% Define the selected MDH geometry, gripper orientation, and joint limits.
cfg.tcpMM = 55;
cfg.gripperMountYawDeg = 90;
cfg.sign = [1 1 1 1 1 -1];
cfg.mdh = [0        0       0.127    0;
           0.02969 -pi/2    0       -pi/2;
           0.108   0       0        0;
           0.020  -pi/2    0.16898  0;
           0       pi/2    0        pi/2;
           0      -pi/2    0.02428  0];
cfg.limitsDeg = [-100 160; -35 70; -120 60; -180 145; -200 30; -180 184];


cfg.local.maxStepMM = 6;
cfg.local.maxJointStepDeg = 4;
cfg.local.chordToleranceMM = 0.10;
cfg.local.orientationToleranceDeg = 0.10;

% Generate and save the path before opening the serial connection.
plan = makeWaypoints(cfg);
plan = planLocalPaths(plan, cfg);
savePlan(plan, cfg);

% Open the controller and arrange cleanup if execution fails.
io = connectRobot(cfg);
cleanup = onCleanup(@() io.close());
logfile = [io.get('prefix') '.mat'];
try
    homeRobot(io, cfg);
    execution = runSequence(io, cfg, plan);
    io.close();
    save(logfile, 'execution', 'plan', '-append');
    plotResults(logfile);
    checkRecordedPath(logfile, plan, cfg);
    fprintf('Task finished. Record: %s\n', logfile);
catch e
    io.set('errorText', e.message);
    io.close();
    fprintf(2, 'Stopped. Record: %s\n', logfile);
    rethrow(e);
end
end

% Define pick-and-place poses and solve their joint targets.
function plan = makeWaypoints(cfg)


pick1 = [-5 310 20];
above1 = [-5 310 65];
raise1 = [0 220 160];
transfer1 = [160 180 160];
outside1 = [240 -73 160];
lower1 = [240 -73 65];
insert1 = [256 -39 65];
place1 = [256 -39 63];
clear1 = [256 -57 78];
withdraw1 = [240 -73 78];
graspRPY1 = [-150 0 0];
placeRPY1 = [-150 0 -5];

pick2 = [11 -290 10];
above2 = [11 -290 55];
raise2 = [0 -220 160];
transfer2 = [160 -180 160];
outside2 = [240 73 160];
lower2 = [240 73 86];
insert2 = [253 43 86];
place2 = [253 43 82];
clear2 = [253 61 99];
withdraw2 = [240 73 99];
graspRPY2 = [150 0 0];


Tzero = forwardKinematics(zeros(1,6), cfg);
homeXYZ = 1000 * Tzero(1:3,4).';
homeRPY = [180 0 -90];


% Specify the ordered motion and gripper actions for both gifts.
steps = {
    'initial_open',        'PWM', 40,   [],         [];
    'gift1_approach',      'G00', 300,  above1,     graspRPY1;
    'gift1_pick',          'G1',  600,  pick1,      graspRPY1;
    'gift1_close',         'PWM', 60,   [],         [];
    'gift1_lift',          'G1',  838,  above1,     graspRPY1;
    'gift1_raise_turn',    'G00', 300,  raise1,     placeRPY1;
    'gift1_transfer1',     'G00', 300,  transfer1,  placeRPY1;
    'gift1_outside',       'G00', 300,  outside1,   placeRPY1;
    'gift1_lower_outside', 'G1',  840,  lower1,     placeRPY1;
    'gift1_insert',        'G1',  420,  insert1,    placeRPY1;
    'gift1_place',         'G1',  300,  place1,     placeRPY1;
    'gift1_open',          'PWM', 40,   [],         [];
    'gift1_clear',         'G1',  300,  clear1,     placeRPY1;
    'gift1_withdraw',      'G1',  600,  withdraw1,  placeRPY1;
    'gift1_retreat',       'G1',  1139, outside1,   placeRPY1;
    'gift2_approach',      'G00', 300,  above2,     graspRPY2;
    'gift2_pick',          'G1',  600,  pick2,      graspRPY2;
    'gift2_close',         'PWM', 60,   [],         [];
    'gift2_lift',          'G1',  834,  above2,     graspRPY2;
    'gift2_raise_turn',    'G00', 300,  raise2,     graspRPY2;
    'gift2_transfer1',     'G00', 300,  transfer2,  graspRPY2;
    'gift2_outside',       'G00', 300,  outside2,   graspRPY2;
    'gift2_lower_outside', 'G1',  840,  lower2,     graspRPY2;
    'gift2_insert',        'G1',  420,  insert2,    graspRPY2;
    'gift2_place',         'G1',  300,  place2,     graspRPY2;
    'gift2_open',          'PWM', 40,   [],         [];
    'gift2_clear',         'G1',  300,  clear2,     graspRPY2;
    'gift2_withdraw',      'G1',  600,  withdraw2,  graspRPY2;
    'gift2_retreat',       'G1',  1008, outside2,   graspRPY2;
    'gift2_return_zero',   'G00', 300,  homeXYZ,    homeRPY
};

actions = struct('name', {}, 'kind', {}, 'Q', {}, 'F', {}, ...
    'lines', {}, 'pwm', {}, 'motionMode', {});
q = zeros(1,6);
report = zeros(0,16);
names = strings(0,1);

for k = 1:size(steps,1)
    name = steps{k,1};
    mode = steps{k,2};
    value = steps{k,3};

    if strcmp(mode, 'PWM')
        kind = 'pwm';
        F = 0;
        pwm = value;
        line = strings(0,1);
    else
        pMM = steps{k,4};
        rpy = steps{k,5};
        R = rpyMatrix(rpy);
        seed = q;

        if endsWith(name, '_approach')
            az = atan2d(pMM(2), pMM(1));
            seed = [az 40 0 0 -70 cfg.gripperMountYawDeg-az];
            seed = min(cfg.limitsDeg(:,2).', max(cfg.limitsDeg(:,1).', seed));
        elseif endsWith(name, '_return_zero')
            seed = zeros(1,6);
        end

        [solution, iterations] = solveIK(pMM, R, seed, cfg);
        q = round(solution,4);
        q(abs(q) < 0.00005) = 0;

        T = forwardKinematics(q, cfg);
        positionErrorMM = norm(1000*T(1:3,4).' - pMM);
        rotationErrorDeg = acosd(max(-1,min(1,(trace(R*T(1:3,1:3).')-1)/2)));
        assert(positionErrorMM < 0.002 && norm(R-T(1:3,1:3),'fro') < 3e-5, ...
            'Task4:IKPrecision', 'IK target does not match the requested pose.');

        kind = 'move';
        F = value;
        pwm = NaN;
        line = string(sprintf('%sX%.4fY%.4fZ%.4fA%.4fB%.4fC%.4fF%d\r\n', mode, q, F));
        names(end+1,1) = string(name);
        report(end+1,:) = [pMM rpy q iterations positionErrorMM rotationErrorDeg F];
    end

    actions(end+1) = struct('name', name, 'kind', kind, 'Q', q, 'F', F, ...
        'lines', line, 'pwm', pwm, 'motionMode', mode);
end

ikReport = array2table(report, 'VariableNames', ...
    {'X_mm','Y_mm','Z_mm','Roll_deg','Pitch_deg','Yaw_deg', ...
     'J1_deg','J2_deg','J3_deg','J4_deg','J5_deg','J6_deg', ...
     'Iterations','PositionError_mm','RotationError_deg','Feed'});
ikReport = addvars(ikReport, names, 'Before', 1, 'NewVariableNames', 'Action');
plan = struct('actions', actions, 'ikReport', ikReport, ...
    'method', 'modified-DH model and damped Newton IK');
writetable(ikReport, fullfile(cfg.out, 'ik_waypoints.csv'));
end

% Expand local Cartesian moves into checked joint commands.
function plan=planLocalPaths(plan,cfg)

qA=zeros(1,6);report=struct('Action',{},'Targets',{},'Length_mm',{},...
 'MaxJointStep_deg',{},'SampledChordError_mm',{},'SampledOrientationError_deg',{});
for k=1:numel(plan.actions)
 a=plan.actions(k);plan.actions(k).startQ=qA;
 plan.actions(k).desiredXYZ=[];plan.actions(k).desiredR=[];
 plan.actions(k).progress=[];plan.actions(k).pathType='gripper';
 if ~strcmp(a.kind,'move'),continue;end
 qB=a.Q(end,:);A=forwardKinematics(qA,cfg);B=forwardKinematics(qB,cfg);
 if strcmp(a.motionMode,'G00')
  plan.actions(k).pathType='controller_PTP';
  plan.actions(k).desiredXYZ=1000*B(1:3,4).';
  plan.actions(k).desiredR=B(1:3,1:3);plan.actions(k).progress=1;
 else
  pA=1000*A(1:3,4).';pB=1000*B(1:3,4).';
  lengthMM=norm(pB-pA);
  n=max([1 ceil(lengthMM/cfg.local.maxStepMM) ceil(max(abs(qB-qA))/cfg.local.maxJointStepDeg)]);
  for refinement=0:8
   u=(0:n)'/n;Q=zeros(n+1,6);Q(1,:)=qA;P=pA+u*(pB-pA);R=zeros(3,3,n+1);
   for j=1:n+1
    R(:,:,j)=interpolateRotation(A(1:3,1:3),B(1:3,1:3),u(j));
    if j>1
     solution=solveIK(P(j,:),R(:,:,j),Q(j-1,:),cfg);Q(j,:)=round(solution,4);
    end
   end

   assert(max(abs(Q(end,:)-qB))<.002,'Task4:Branch','Local IK changed endpoint branch. No motion sent.');
   Q(end,:)=qB;Q(abs(Q)<.00005)=0;
   chordError=0;angleError=0;
   for j=1:n
    for v=linspace(0,1,21)
     T=forwardKinematics((1-v)*Q(j,:)+v*Q(j+1,:),cfg);s=(j-1+v)/n;
     desiredR=interpolateRotation(A(1:3,1:3),B(1:3,1:3),s);
     chordError=max(chordError,norm(1000*T(1:3,4).'-(pA+s*(pB-pA))));
     angleError=max(angleError,rotationError(T(1:3,1:3),desiredR));
    end
   end
   maxStep=max(abs(diff(Q)),[],'all');
   if chordError<=cfg.local.chordToleranceMM && angleError<=cfg.local.orientationToleranceDeg && ...
      maxStep<=cfg.local.maxJointStepDeg,break;end
   assert(refinement<8,'Task4:PathResolution','Local path did not meet geometric tolerance. No motion sent.');
   n=2*n;
  end
  assert(all(Q>=cfg.limitsDeg(:,1).'-1e-9 & Q<=cfg.limitsDeg(:,2).'+1e-9,'all'),...
   'Task4:LocalLimits','Local path exceeds joint bounds. No motion sent.');
  lines=strings(n,1);
  for j=1:n
   lines(j)=string(sprintf('G1X%.4fY%.4fZ%.4fA%.4fB%.4fC%.4fF%d\r\n',Q(j+1,:),a.F));
  end
  plan.actions(k).Q=Q(2:end,:);plan.actions(k).lines=lines;
  plan.actions(k).desiredXYZ=P(2:end,:);plan.actions(k).desiredR=R(:,:,2:end);
  plan.actions(k).progress=u(2:end);plan.actions(k).pathType='planned_Cartesian_line';
  report(end+1)=struct('Action',string(a.name),'Targets',n,'Length_mm',lengthMM,...
   'MaxJointStep_deg',maxStep,'SampledChordError_mm',chordError,'SampledOrientationError_deg',angleError);
  fprintf('%-23s %2d transmitted path points, sampled chord error %.4f mm\n',a.name,n,chordError);
 end
 qA=qB;
end
plan.localReport=struct2table(report);plan.localConfig=cfg.local;
plan.executionPolicy='G00: original endpoints; G1: transmit every Cartesian-line IK sample with buffered ACK flow';
plan.geometryCaveat='Chord tests use joint-linear interpolation and this FK model; not measured physical accuracy or firmware blending bounds';
end

% Interpolate between tool orientations along the shortest rotation.
function R=interpolateRotation(A,B,u)


if u==0,R=A;return;elseif u==1,R=B;return;end
a=rotationQuaternion(A);b=rotationQuaternion(B);d=dot(a,b);
if d<0,b=-b;d=-d;end
d=max(-1,min(1,d));
if d>.9995,q=(1-u)*a+u*b;
else,t=acos(d);q=(sin((1-u)*t)*a+sin(u*t)*b)/sin(t);end
q=q/norm(q);w=q(1);x=q(2);y=q(3);z=q(4);
R=[1-2*(y*y+z*z) 2*(x*y-z*w) 2*(x*z+y*w);...
 2*(x*y+z*w) 1-2*(x*x+z*z) 2*(y*z-x*w);...
 2*(x*z-y*w) 2*(y*z+x*w) 1-2*(x*x+y*y)];
end

% Convert a rotation matrix to a scalar-first unit quaternion.
function q=rotationQuaternion(R)

tr=trace(R);
if tr>0
 s=2*sqrt(tr+1);q=[s/4 (R(3,2)-R(2,3))/s (R(1,3)-R(3,1))/s (R(2,1)-R(1,2))/s];
elseif R(1,1)>=R(2,2)&&R(1,1)>=R(3,3)
 s=2*sqrt(1+R(1,1)-R(2,2)-R(3,3));q=[(R(3,2)-R(2,3))/s s/4 (R(1,2)+R(2,1))/s (R(1,3)+R(3,1))/s];
elseif R(2,2)>=R(3,3)
 s=2*sqrt(1+R(2,2)-R(1,1)-R(3,3));q=[(R(1,3)-R(3,1))/s (R(1,2)+R(2,1))/s s/4 (R(2,3)+R(3,2))/s];
else
 s=2*sqrt(1+R(3,3)-R(1,1)-R(2,2));q=[(R(2,1)-R(1,2))/s (R(1,3)+R(3,1))/s (R(2,3)+R(3,2))/s s/4];
end
q=q/norm(q);
end

% Measure the angular difference between two tool orientations.
function e=rotationError(A,B)
e=acosd(max(-1,min(1,(trace(A*B.')-1)/2)));
end

% Save the verified waypoint and command plan before execution.
function savePlan(plan,cfg)

values=zeros(0,14);names=strings(0,1);modes=names;sequence=0;
fid=fopen(fullfile(cfg.out,'planned_joint_commands.txt'),'w');assert(fid>=0);
cleanup=onCleanup(@()fclose(fid));
for k=1:numel(plan.actions)
 a=plan.actions(k);
 if ~strcmp(a.kind,'move'),continue;end
 for j=1:size(a.Q,1)
  sequence=sequence+1;names(end+1,1)=string(a.name);modes(end+1,1)=string(a.motionMode);
  values(end+1,:)=[sequence k j a.progress(j) a.Q(j,:) a.desiredXYZ(j,:) a.F];
  fprintf(fid,'%s',char(a.lines(j)));
 end
end
tab=array2table(values,'VariableNames',{'Command','ActionIndex','LocalPoint','Progress',...
 'J1_deg','J2_deg','J3_deg','J4_deg','J5_deg','J6_deg','TCP_X_mm','TCP_Y_mm','TCP_Z_mm','Feed'});
tab=addvars(tab,names,modes,'After',2,'NewVariableNames',{'Action','Mode'});
writetable(tab,fullfile(cfg.out,'planned_sent_points.csv'));
writetable(plan.localReport,fullfile(cfg.out,'local_path_checks.csv'));
save(fullfile(cfg.out,'runtime_ik_plan.mat'),'plan');
fprintf('Prepared %d motion commands: %d original G00 endpoints + %d local G1 points.\n',...
 sequence,sum(modes=="G00"),sum(modes=="G1"));
end

% Compare the recorded tool path with the planned segments.
function checkRecordedPath(filename,plan,cfg)


d=load(filename,'log');r=d.log.samples;if isempty(r),return;end
v=zeros(0,4);
for i=1:size(r,1)
 k=r(i,2);if k<1||k>numel(plan.actions),continue;end
 a=plan.actions(k);if ~strcmp(a.kind,'move')||~strcmp(a.motionMode,'G1'),continue;end
 last=k;
 while last<numel(plan.actions)&&strcmp(plan.actions(last+1).kind,'move')&&...
   strcmp(plan.actions(last+1).motionMode,'G1'),last=last+1;end
 T=forwardKinematics(r(i,3:8),cfg);p=1000*T(1:3,4).';best=inf;bestAngle=NaN;
 for j=k:last
  b=plan.actions(j);A=forwardKinematics(b.startQ,cfg);B=forwardKinematics(b.Q(end,:),cfg);
  pa=1000*A(1:3,4).';pb=1000*B(1:3,4).';delta=pb-pa;
  u=max(0,min(1,dot(p-pa,delta)/max(dot(delta,delta),eps)));distance=norm(p-(pa+u*delta));
  if distance<best
   best=distance;R=interpolateRotation(A(1:3,1:3),B(1:3,1:3),u);
   bestAngle=rotationError(T(1:3,1:3),R);
  end
 end
 v(end+1,:)=[r(i,1) k best bestAngle];
end
tab=array2table(v,'VariableNames',{'Time_s','BatchStartAction','FKDistanceToPlannedLine_mm','OrientationError_deg'});
writetable(tab,[filename(1:end-4) '_local_path_comparison.csv']);
end

% Convert roll, pitch, and yaw to a rotation matrix.
function R=rpyMatrix(rpyDeg)

a=deg2rad(rpyDeg);cr=cos(a(1));sr=sin(a(1));cp=cos(a(2));sp=sin(a(2));cy=cos(a(3));sy=sin(a(3));
R=[cy -sy 0;sy cy 0;0 0 1]*[cp 0 sp;0 1 0;-sp 0 cp]*[1 0 0;0 cr -sr;0 sr cr];
end

% Solve a target pose within joint limits using damped iterations.
function [q,iterations]=solveIK(pMM,R,seedDeg,cfg)


q=seedDeg(:);lo=cfg.limitsDeg(:,1);hi=cfg.limitsDeg(:,2);
y=[pMM(:)/1000;.08*R(:)];
for iterations=0:199
 [T,J]=forwardKinematics(q,cfg);e=y-[T(1:3,4);.08*reshape(T(1:3,1:3),9,1)];
 if norm(e)<1e-11,q=q.';return;end
 [U,S,V]=svd(J,'econ');d=diag(S);lambda=1e-5;

 step=rad2deg(V*((d./(d.^2+lambda^2)).*(U.'*e)));
 step=step*min(1,8/max(1e-12,max(abs(step))));improved=false;
 for k=0:15
  trial=min(hi,max(lo,q+step*2^-k));Tt=forwardKinematics(trial,cfg);
  et=y-[Tt(1:3,4);.08*reshape(Tt(1:3,1:3),9,1)];
  if norm(et)<norm(e),q=trial;improved=true;break;end
 end
 if ~improved,break;end
end
error('Task4:IK','IK did not converge at [%.6f %.6f %.6f] mm. No motion sent.',pMM(1),pMM(2),pMM(3));
end

% Execute motion and gripper actions in their planned order.
function summary=runSequence(io,cfg,plan)




summary=struct('motionBatches',0,'waypointsSent',0,'pwmEvents',0,...
 'nativePTPTargets',0,'precisionTargets',0);
summary.segments=struct('first',{},'last',{},'mode',{},'targets',{},'elapsedSeconds',{});
k=1;
while k<=numel(plan.actions)
 a=plan.actions(k);io.set('stage',k);
 if strcmp(a.kind,'move')
  last=k;
  if strcmp(a.motionMode,'G1')
   while last<numel(plan.actions) && strcmp(plan.actions(last+1).kind,'move') && ...
     strcmp(plan.actions(last+1).motionMode,'G1'),last=last+1;end
  end
  lines=strings(0,1);
  for j=k:last
   b=plan.actions(j);
   lines=[lines;b.lines(:)];
  end
  fprintf('%s: %s -> %s (%d target(s)).\n',a.motionMode,a.name,plan.actions(last).name,numel(lines));

  io.command(['M21 G90 ' a.motionMode]);
  settlePoll=cfg.poll;
  if any(strcmp(plan.actions(last).name,{'gift1_approach','gift2_approach'}))
   settlePoll=min(cfg.poll,cfg.approachStablePoll);
  end
  started=io.now();io.stream(lines);io.arrival(plan.actions(last).Q(end,:),settlePoll);
  summary.segments(end+1)=struct('first',a.name,'last',plan.actions(last).name,...
   'mode',a.motionMode,'targets',numel(lines),'elapsedSeconds',io.now()-started);
  summary.motionBatches=summary.motionBatches+1;
  summary.waypointsSent=summary.waypointsSent+numel(lines);
  if strcmp(a.motionMode,'G00'),summary.nativePTPTargets=summary.nativePTPTargets+numel(lines);
  else,summary.precisionTargets=summary.precisionTargets+numel(lines);end
  k=last+1;
 else
  fprintf('%s: PWM %d after confirmed arrival.\n',a.name,a.pwm);
  p=io.status();assert(strcmpi(p.state,'Idle'),'PWM requires Idle');
  assert(max(abs(p.jointDegrees-a.Q(end,:)))<=cfg.arrivalDeg,'Wrong pose before PWM');
  io.command(sprintf('M3S%d',a.pwm));t=io.now();
  while io.now()-t<cfg.gripWait
   p=io.status();assert(strcmpi(p.state,'Idle')&&max(abs(p.jointDegrees-a.Q(end,:)))<=cfg.arrivalDeg,...
    'Arm moved unexpectedly during PWM');pause(cfg.poll);
  end
  summary.pwmEvents=summary.pwmEvents+1;k=k+1;
 end
end
io.set('completed',true);
end

% Home the controller and verify its ready state.
function homeRobot(io,cfg)

io.set('allowAlarm',true);p=io.status();assert(any(strcmpi(p.state,["Idle","Alarm"])),...
 'State %s: do not resume old buffered motion. RESET/power-cycle, then restart.',p.state);
io.set('allowAlarm',true);io.set('active',true);
fprintf('Homing, then verify six-axis zero...\n');
io.command('$h',cfg.homingTimeout);
t=io.now();stable=0;
while io.now()-t<cfg.homingTimeout
 p=io.status();
 if strcmpi(p.state,'Idle')&&max(abs(p.jointDegrees))<=cfg.arrivalDeg,stable=stable+1;else,stable=0;end
 if stable>=cfg.stableSamples
  io.set('allowAlarm',false);io.set('active',false);return;
 end
 pause(cfg.poll);
end
error('Task4:Homing','Homing did not reach Idle and six-axis zero; Task4 not started.');
end

% Extract the controller state and joint angles from a status frame.
function p=parseStatus(raw)

p=struct('frameFound',false,'state',"",'angleRecognized',false,...
 'angleOrder',"",'jointDegrees',nan(1,6),'cartesianMM',nan(1,3),'rpyDeg',nan(1,3),'pwm',NaN,'raw',char(raw));
frames=regexp(char(raw),'<([^<>]+)>','tokens');
if isempty(frames),return;end
body=frames{end}{1};p.frameFound=true;
state=regexp(body,'^\s*([^,|]+)','tokens','once');
if ~isempty(state),p.state=strtrim(string(state{1}));end
[token,~,finish]=regexp(body,'(?i)Angle\(([A-Z]+)\)\s*:\s*','tokens','start','end','once');
if isempty(token),return;end
order=upper(token{1});p.angleOrder=string(order);
if ~(strcmp(sort(order),'ABCXYZ') || strcmp(sort(order),'ABCDXYZ')),return;end
suffix=body(finish+1:end);values=nan(1,numel(order));
pattern='^\s*([-+]?(?:\d+\.?\d*|\.\d+)(?:[eE][-+]?\d+)?)\s*(?:,|\||$)';
for k=1:numel(order)
 [a,~,e]=regexp(suffix,pattern,'tokens','start','end','once');
 if isempty(a),return;end
 values(k)=str2double(a{1});suffix=suffix(e+1:end);
end
if any(~isfinite(values)),return;end
wanted='XYZABC';
for k=1:6,p.jointDegrees(k)=values(order==wanted(k));end
p.angleRecognized=true;
n='([-+]?(?:\d+\.?\d*|\.\d+)(?:[eE][-+]?\d+)?)';
pattern=['(?i)Cartesian coordinate\(XYZ RxRyRz\)\s*:\s*' n repmat(['\s*,\s*' n],1,5)];
v=regexp(body,pattern,'tokens','once');
if ~isempty(v),values=str2double(v);p.cartesianMM=values(1:3);p.rpyDeg=values(4:6);end
v=regexp(body,'(?i)Pump PWM\s*:\s*([-+]?\d+(?:\.\d+)?)','tokens','once');
if ~isempty(v),p.pwm=str2double(v{1});end
end

% Evaluate the MDH chain and its pose Jacobian.
function [T,J]=forwardKinematics(qDeg,cfg)

q=deg2rad(qDeg(:)).*cfg.sign(:);T=eye(4);Z=zeros(3,6);O=Z;
for i=1:6
 a=cfg.mdh(i,1);al=cfg.mdh(i,2);d=cfg.mdh(i,3);t=q(i)+cfg.mdh(i,4);
 ct=cos(t);st=sin(t);ca=cos(al);sa=sin(al);
 T=T*[ct -st 0 a;ca*st ca*ct -sa -d*sa;sa*st sa*ct ca d*ca;0 0 0 1];
 Z(:,i)=T(1:3,3)*cfg.sign(i);O(:,i)=T(1:3,4);
end
T(1:3,4)=T(1:3,4)+T(1:3,3)*cfg.tcpMM/1000;
yaw=deg2rad(cfg.gripperMountYawDeg);
T(1:3,1:3)=T(1:3,1:3)*[cos(yaw) -sin(yaw) 0;sin(yaw) cos(yaw) 0;0 0 1];
if nargout<2,return;end

J=zeros(12,6);R=T(1:3,1:3);
for i=1:6
 z=Z(:,i);S=[0 -z(3) z(2);z(3) 0 -z(1);-z(2) z(1) 0];
 J(:,i)=[cross(z,T(1:3,4)-O(:,i));.08*reshape(S*R,9,1)];
end
end

% Plot the recorded motion from the saved log.
function plotResults(filename)

data = load(filename, 'log');
samples = data.log.samples;
samples = samples(samples(:,2) > 0, :);
if size(samples,1) < 3
    return;
end

[t, index] = unique(samples(:,1));
t = t - t(1);
q = samples(index,3:8);
cfg = data.log.config;
speed = nan(size(q));
tcp = zeros(size(q,1),3);
for joint = 1:6
    speed(:,joint) = gradient(q(:,joint), t);
end
for k = 1:size(q,1)
    T = forwardKinematics(q(k,:), cfg);
    tcp(k,:) = 1000 * T(1:3,4).';
end


gaps = find(diff(t) > 0.5);
speed(unique([gaps; gaps+1]),:) = NaN;
qPlot = q;
tcpPlot = tcp;
qPlot(gaps+1,:) = NaN;
tcpPlot(gaps+1,:) = NaN;
prefix = filename(1:end-4);

f = figure('Name', 'Task4 - tip trajectory', 'Color', 'w');
plot3(tcpPlot(:,1), tcpPlot(:,2), tcpPlot(:,3), 'LineWidth', 1.3);
xlabel('X (mm)');
ylabel('Y (mm)');
zlabel('Z (mm)');
title('Robot tip trajectory - controller reports + FK');
grid on;
axis equal;
view(3);
exportgraphics(f, [prefix '_tip_trajectory.png'], 'Resolution', 150);

f = figure('Name', 'Task4 - joint positions', 'Color', 'w', 'Position', [80 80 1100 750]);
layout = tiledlayout(3,2, 'TileSpacing', 'compact', 'Padding', 'compact');
for joint = 1:6
    nexttile;
    plot(t, qPlot(:,joint), 'LineWidth', 1.2);
    title(sprintf('Joint %d', joint));
    xlabel('Time (s)');
    ylabel('Angle (deg)');
    grid on;
end
title(layout, 'Joint positions - controller reports');
exportgraphics(f, [prefix '_joint_positions.png'], 'Resolution', 150);

f = figure('Name', 'Task4 - joint speeds', 'Color', 'w', 'Position', [100 100 1100 750]);
layout = tiledlayout(3,2, 'TileSpacing', 'compact', 'Padding', 'compact');
for joint = 1:6
    nexttile;
    plot(t, speed(:,joint), 'LineWidth', 1.2);
    title(sprintf('Joint %d', joint));
    xlabel('Time (s)');
    ylabel('Speed (deg/s)');
    grid on;
end
title(layout, 'Joint speeds - estimated from controller reports');
exportgraphics(f, [prefix '_joint_speeds.png'], 'Resolution', 150);

writetable(array2table([t q speed tcp], 'VariableNames', ...
    {'Time_s','J1','J2','J3','J4','J5','J6', ...
     'V1','V2','V3','V4','V5','V6','TCP_X','TCP_Y','TCP_Z'}), [prefix '_samples.csv']);
end

% Open the serial connection and manage command and status traffic.
function io=connectRobot(cfg)

o=struct();
o.c=[];
o.transport=[];
o.timer=[];
o.prefix=[];
o.rawId=-1;
o.closed=false;
o.active=false;
o.allowAlarm=false;
o.buffer='';
o.inFlight=[];
o.sent=0;
o.acked=0;
o.lastAckTime=0;
o.lastQuery=-inf;
o.queryPending=false;
o.queryAt=0;
o.latest=[];
o.samples=zeros(0,15);
o.stage=0;
o.maxInFlight=0;
o.completed=false;
o.errorText='';
o.now=@now;
o.raw=@raw;
o.sendBytes=@sendBytes;
o.enqueue=@enqueue;
o.pump=@pump;
o.poll=@poll;
o.awaitPendingStatus=@awaitPendingStatus;
o.status=@status;
o.command=@command;
o.stream=@stream;
o.arrival=@arrival;
o.close=@close;
io=struct();
io.now=@now;
io.status=@status;
io.command=@command;
io.stream=@stream;
io.arrival=@arrival;
io.close=@close;
io.get=@getState;io.set=@setState;
  o.c=cfg;o.timer=tic;o.prefix=fullfile(cfg.out,['task4_keypoints_' char(datetime('now','Format','yyyyMMdd_HHmmss_SSS'))]);
  o.rawId=fopen([o.prefix '_raw.txt'],'w');assert(o.rawId>=0);
  try
   o.transport=serialport(cfg.port,cfg.baud,'Timeout',1);configureTerminator(o.transport,'LF');pause(2);
  catch e
   o.errorText=e.message;o.close();rethrow(e);
  end
 % Read one value from the connection state.
 function value=getState(name)
  value=o.(name);
 end
 % Update one value in the connection state.
 function setState(name,value)
  o.(name)=value;
 end
 % Read elapsed time on the connection clock.
 function t=now(),t=toc(o.timer);end

 % Timestamp a serial message in the raw log.
 function raw(kind,text)
  if o.rawId>=0,fprintf(o.rawId,'[%.6f] %s %s\n',o.now(),kind,strrep(strrep(char(text),sprintf('\r'),'\r'),sprintf('\n'),'\n'));end
 end

 % Log and send a command to the controller.
 function sendBytes(text)
  o.raw('TX',text);write(o.transport,uint8(char(text)),'uint8');
 end

 % Queue a motion line for acknowledged transmission.
 function enqueue(line)
  assert(~o.queryPending,'Finish the pending status response before sending G-code');
  n=numel(uint8(char(line)));assert(n+sum(o.inFlight)<=o.c.rxBufferBytes,'RX budget exceeded');
  if isempty(o.inFlight),o.lastAckTime=o.now();end
  o.inFlight(end+1)=n;o.sent=o.sent+1;o.maxInFlight=max(o.maxInFlight,sum(o.inFlight));o.sendBytes(line);
 end

 % Process serial replies and update acknowledgement and status state.
 function pump()
  n=o.transport.NumBytesAvailable;if n==0,return;end
  raw=char(reshape(read(o.transport,n,'uint8'),1,[]));o.raw('RX',raw);o.buffer=[o.buffer raw];

  while true
   [a,b]=regexp(o.buffer,'<[^<>]*>','start','end','once');if isempty(a),break;end
   p=parseStatus(o.buffer(a:b));o.buffer(a:b)=[];
   assert(p.frameFound&&p.angleRecognized,'Unrecognised controller status format.');
   o.latest=p;o.queryPending=false;
   o.samples(end+1,:)=[o.now() o.stage p.jointDegrees p.cartesianMM p.rpyDeg p.pwm];
   if ~o.allowAlarm
    assert(~any(strcmpi(p.state,["Alarm","Hold","Door","Sleep"])),...
     'Controller state %s; reset/re-home before restarting. No automatic resume.',p.state);
   end
  end
  while true
   pos=find(o.buffer==newline,1);if isempty(pos),break;end

   opening=find(o.buffer=='<',1);if ~isempty(opening)&&opening<pos,break;end
   line=strtrim(o.buffer(1:pos));o.buffer=o.buffer(pos+1:end);if isempty(line),continue;end
   if strcmpi(line,'ok')
    assert(~isempty(o.inFlight),'Unexpected ok; serial session not synchronised.');
    o.inFlight(1)=[];o.acked=o.acked+1;o.lastAckTime=o.now();
   elseif ~isempty(regexpi(line,'(^|\W)(error|alarm|warning)(\W|$)|^[EA]\d+','once'))
    error('Task4:Controller','Controller reply: %s',line);
   end
  end
  assert(numel(o.buffer)<65536,'Receive parser overflow');
 end

 % Request fresh status without overlapping pending requests.
 function poll(force)
  if nargin<1,force=false;end
  o.pump();
  assert(isempty(o.inFlight),'Status queries are forbidden while command acknowledgements are pending');
  if o.queryPending
   assert(o.now()-o.queryAt<o.c.statusTimeout,'Status response timeout; execution stopped');return;
  end
  if force||o.now()-o.lastQuery>=o.c.poll
   o.sendBytes('?');o.queryPending=true;o.queryAt=o.now();o.lastQuery=o.now();
  end
 end

 % Wait for the outstanding status reply.
 function awaitPendingStatus()

  while o.queryPending
   o.pump();
   if ~o.queryPending,break;end
   assert(o.now()-o.queryAt<o.c.statusTimeout,'Pending status response timeout; no new G-code sent');
   pause(.003);
  end
 end

 % Request and return a fresh controller status.
 function p=status()
  assert(isempty(o.inFlight),'Wait for all command acknowledgements before querying status');
  if ~o.queryPending,o.poll(true);end
  o.awaitPendingStatus();p=o.latest;
  assert(~isempty(p),'No complete status received');
 end

 % Send one command and wait for its acknowledgement.
 function command(cmd,timeout)
  if nargin<2,timeout=o.c.ackTimeout;end
  o.awaitPendingStatus();
  assert(isempty(o.inFlight),'Previous command acknowledgements pending');
  goal=o.sent+1;o.enqueue(string(cmd)+string(sprintf('\r\n')));t=o.now();
  while o.acked<goal
   o.pump();assert(o.now()-t<timeout,'No acknowledgement for %s',cmd);pause(.003);
  end
 end

 % Send planned commands within the controller buffer limit.
 function stream(lines)
  o.awaitPendingStatus();
  assert(isempty(o.inFlight),'Stream started with outstanding replies');
  o.active=true;first=o.sent;next=1;t=o.now();lastSampleAck=first;
  while o.acked<first+numel(lines)
   while next<=numel(lines)&&sum(o.inFlight)+numel(uint8(char(lines(next))))<=o.c.rxBufferBytes
    o.enqueue(lines(next));next=next+1;
   end
   o.pump();


   if next<=numel(lines)&&isempty(o.inFlight)&&o.acked-lastSampleAck>=o.c.streamStatusBlocks&&...
      o.now()-o.lastQuery>=o.c.streamStatusPeriod
    o.poll(true);o.awaitPendingStatus();lastSampleAck=o.acked;
   end
   assert(o.now()-o.lastAckTime<o.c.ackTimeout,'Stream acknowledgement timeout (stage %d, accepted %d/%d blocks); no retransmission',o.stage,o.acked-first,numel(lines));
   assert(o.now()-t<o.c.moveTimeout,'Stream duration timeout');pause(.002);
  end

 end

 % Confirm a stable arrival before continuing the sequence.
 function arrival(q,settlePoll)
  if nargin<2,settlePoll=o.c.poll;end


  t=o.now();stable=0;
  while o.now()-t<o.c.moveTimeout
   p=o.status();
   if strcmpi(p.state,'Idle')&&max(abs(p.jointDegrees-q))<=o.c.arrivalDeg,stable=stable+1;else,stable=0;end
   if stable>=o.c.stableSamples
    o.active=false;return;
   end
   if stable>0,pause(settlePoll);else,pause(o.c.poll);end
  end
  error('Task4:Arrival','Did not reach expected joint angles. PWM not changed.');
 end

 % Close the connection, save the log, and request feed hold if motion is incomplete.
 function close()

  if o.closed,return;end;o.closed=true;
  if o.active
   try,o.sendBytes('!');catch,end
   fprintf(2,'Motion incomplete: feed hold requested. If still moving, press base RESET. No automatic gripper release.\n');
  end
  try
   log=struct('completed',o.completed,'error',o.errorText,'samples',o.samples,...
    'sent',o.sent,'acked',o.acked,'maxInFlightBytes',o.maxInFlight,'config',o.c,'ioVersion','hybrid-local-cartesian-buffered',...
    'pendingCommandBytes',o.inFlight,'pendingStatus',o.queryPending,...
    'isMock',false);
   save([o.prefix '.mat'],'log');
  catch,end
  if o.rawId>=0,fclose(o.rawId);o.rawId=-1;end
  if ~isempty(o.transport),try,delete(o.transport);catch,end;end
 end

end
