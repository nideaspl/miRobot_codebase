function bonus_run_mirobot()
% Execute the verified Bonus drawing trajectory on the physical robot.

drawingPipeline = bonus_drawing_pipeline();
clc; close all; [cfg,currentPlan]=drawingPipeline.generate_paths();
root=fileparts(mfilename('fullpath')); addpath(fullfile(fileparts(root),'Task1'));
[robot,model]=drawingPipeline.build_robot(cfg);
% Load a validated simulation trajectory and check that it matches the current drawing.
verifiedFile=fullfile(root,'result','bonus_coppeliasim_results.mat');
assert(isfile(verifiedFile),'Bonus:SimulationEvidence', ...
    'Run bonus_run_simulation() successfully before the real robot.');
verified=load(verifiedFile);
required={'cfg','plan','tipCommand','penDown','figureId','qPhysical','penTiltDeg'};
assert(all(isfield(verified,required)),'Bonus:SimulationEvidence', ...
    'The CoppeliaSim result is incomplete; rerun bonus_run_simulation().');
tool={'penOffsetMm','penDropMm','penTailMm','penAzimuthDeg','planarJ5Deg', ...
    'travelLiftMm','strokeLiftMm','boardTiltDeg','boardLateralRiseMm','boardLateralSpanMm', ...
    'rowVMm','outerDropMm','penNormal','maxPenTiltDeg'};
assert(all(isfield(verified.cfg,tool)) && ...
    all(cellfun(@(f) abs(verified.cfg.(f)-cfg.(f))<1e-9,tool)) && ...
    abs(verified.cfg.boardLowEdgeXMm-cfg.boardLowEdgeXMm)<1e-9 && ...
    strcmp(string(verified.cfg.layout),string(cfg.layout)), ...
    'Bonus:ConfigurationChanged', ...
    'Pen geometry, board placement or layout changed after simulation. Rerun bonus_run_simulation().');
plan=verified.plan;
assert(isequal({plan.figures.strokesXyz},{currentPlan.figures.strokesXyz}), ...
    'Bonus:StrokesChanged','Drawing strokes changed. Rerun bonus_run_simulation().');
referenceTrajectory=struct('q',verified.qPhysical+model.thetaOffsets, ...
    'tip',verified.tipCommand,'penDown',logical(verified.penDown), ...
    'figureId',verified.figureId,'tiltDeg',verified.penTiltDeg);
referenceQDeg=round(rad2deg(verified.qPhysical),3);
assert(size(referenceQDeg,1)==size(referenceTrajectory.tip,1),'Bonus:SimulationEvidence', ...
    'Simulation joint and pen-tip histories have different lengths.');
planningLimits=model.planningJointLimitsDeg;
assert(all(referenceQDeg>=planningLimits(:,1).'-1e-6 & ...
    referenceQDeg<=planningLimits(:,2).'+1e-6,'all'), ...
    'Bonus:JointLimit','The verified trajectory violates a physical joint limit.');
jointStep=max(abs(diff(referenceQDeg)),[],'all');
assert(jointStep<5,'Bonus:BranchJump', ...
    'The verified trajectory contains a %.2f-degree adjacent joint jump.',jointStep);
% Convert model joints to controller joints and validate the command plan.
hw=hardwareConfig(cfg);

hw.modelToNativeSign=model.modelToNativeSign;
nativeReferenceQDeg=referenceQDeg.*hw.modelToNativeSign;
jointLimits=model.jointLimitsDeg;
assert(all(nativeReferenceQDeg>=jointLimits(:,1).'-1e-6 & ...
    nativeReferenceQDeg<=jointLimits(:,2).'+1e-6,'all'), ...
    'Bonus:NativeJointLimit','The converted trajectory exceeds a controller joint limit.');
hardwarePlan=buildHardwarePlan(robot,model,referenceTrajectory,referenceQDeg,cfg,hw);
rows=hardwarePlan.rows;
qDeg=nativeReferenceQDeg(rows,:);
drawingLines=jointLines(qDeg(2:end,:),hw.drawFeed,hw.rxBufferBytes);
distance=vecnorm(diff(qDeg),2,2);
assert(all(distance>0),'Bonus:DuplicateCommand','The hardware plan contains a repeated joint target.');
planTime=[0;cumsum(60*distance./hw.drawFeed)];


% Check the pen and gripper clearance from home to the first stroke.
fraction=linspace(0,1,60).'; clearance=inf;
for k=1:numel(fraction)
    qk=fraction(k)*deg2rad(referenceQDeg(rows(1),:))+model.thetaOffsets;
    T=getTransform(robot,qk,model.tcpName);
    clearance=min([clearance,(1000*T(1:3,4).'-cfg.boardCenterMm)*cfg.normal.', ...
        drawingPipeline.tool_clearance(robot,model,qk,cfg)]);
end
assert(clearance>10,'Bonus:Approach', ...
    'Home-to-start: pen tip or gripper passes %.1f mm above the paper/table.',clearance);

% Open the real controller only after the trajectory checks pass.
port=sprintf('COM%d',cfg.real.comPort); available=string(serialportlist('available'));
assert(any(strcmpi(available,port)),'Bonus:Port','%s unavailable. Available: %s', ...
    port,strjoin(available,', '));
s=serialport(port,115200,'Timeout',2); configureTerminator(s,'LF');
cleanup=onCleanup(@()closeSerial(s));
phase="Homing";
activeTarget=zeros(1,6);
measured=zeros(0,14);
ackTime=nan(size(qDeg,1)-1,1);
clock=tic;
try
    fprintf('Homing started.\n'); homeRobot(s,hw); fprintf('Homing completed.\n');

    phase="Approach above the first stroke";
    activeTarget=qDeg(1,:);
    fprintf('Moving to drawing start.\n');
    sendJoints(s,activeTarget,hw.drawFeed); waitAck(s,3);
    approach=waitJoints(s,activeTarget,clock,0,hw);

    finalStatus=approach(end,:);
    modelQ=deg2rad(finalStatus(3:8).*hw.modelToNativeSign)+model.thetaOffsets;
    flange=getTransform(robot,modelQ,model.frame6Name);
    flangeError=norm(1000*flange(1:3,4).'-finalStatus(9:11));
    assert(isfinite(flangeError)&&flangeError<=hw.flangeToleranceMm, ...
        'Bonus:ApproachPose','Controller flange differs from model by %.1f mm.',flangeError);
    fprintf('Approach reached (pen lifted).\n');
    clock=tic; measured=approach(end,:); measured(1)=0;
    phase="Continuous drawing stream";
    activeTarget=qDeg(end,:);
    fprintf('Drawing all figures in one stream.\n');
    ackTime=streamLines(s,drawingLines,hw,clock);
    phase="Waiting for final pen-up pose";
    measured=[measured;waitJoints(s,activeTarget,clock,0,hw)];
    phase="Exporting results";
    elapsed=toc(clock);
    saveEvidence(cfg,plan,referenceTrajectory,hardwarePlan,qDeg,planTime, ...
        measured,ackTime,elapsed,robot,model,hw.modelToNativeSign);
    fprintf('Bonus drawing sequence completed.\n');
catch errorInfo
    try
        write(s,uint8(char(33)),'uint8');
    catch
    end
    try
        stoppedAt=toc(clock);
        [controllerState,reportedQ,reportedCartesian]=queryStatus(s,.5,true);
        failure=struct('phase',phase,'elapsedSeconds',stoppedAt, ...
            'targetDeg',activeTarget,'reportedDeg',reportedQ, ...
            'controllerCartesian',reportedCartesian,'controllerState',controllerState, ...
            'identifier',errorInfo.identifier,'message',errorInfo.message);
        stamp=char(datetime('now','Format','yyyyMMdd_HHmmss_SSS'));
        filename=fullfile(root,'result',['bonus_mirobot_interrupted_' stamp '.mat']);
        save(filename,'failure','cfg','hardwarePlan','qDeg','measured','ackTime');
    catch

    end
    closeSerial(s); rethrow(errorInfo)
end
end

% Send one joint target at the requested feed rate.
function sendJoints(s,q,feed)
command=sprintf(['M21G90 G01 X%.3fY%.3fZ%.3f' ...
    'A%.3fB%.3fC%.3fF%.0f\r\n'],q,feed);
write(s,uint8(command),'uint8');
end

% Format joint targets within the controller line-length limit.
function lines=jointLines(q,feed,rxBufferBytes)




axisNames='XYZABC'; previous=nan(1,6);
lines=strings(size(q,1),1);
for index=1:size(q,1)
    text="G1";
    for joint=1:6
        if q(index,joint)~=previous(joint)
            word=string(sprintf('%s%.3f',axisNames(joint),q(index,joint)));
            word=regexprep(word,'-0\.000$','0.000'); text=text+word;
        end
    end
    if index==1,text=text+string(sprintf('F%.0f',feed));end
    lines(index)=text+sprintf('\r\n'); previous=q(index,:);
end
assert(all(strlength(lines)<=rxBufferBytes),'Bonus:LineLength','A G-code line is too long.');
end

% Sample status until the robot settles at its joint target.
function measured=waitJoints(s,goal,clock,stage,hw)
measured=zeros(0,14); confirmations=0; timer=tic;
lastQ=[]; lastState="";
while toc(timer)<hw.moveTimeout
    [state,q,cartesian]=queryStatus(s,1);
    if ~isempty(q),lastQ=q;lastState=state;end
    if ~isempty(q)&&~isempty(cartesian)
        measured(end+1,:)=[toc(clock) stage q cartesian];
    end
    if strcmpi(state,'Idle')&&~isempty(q)&&max(abs(q-goal))<hw.arrivalToleranceDeg
        confirmations=confirmations+1;
        if confirmations>=2, return; end
    else
        confirmations=0;
    end
    pause(hw.recordPeriod);
end
error('Bonus:Arrival','Target %s deg was not reached. Last controller state %s, joints %s deg.', ...
    mat2str(goal,4),lastState,mat2str(lastQ,4));
end

% Transmit commands while respecting the receive buffer and acknowledgements.
function ackTime=streamLines(s,lines,hw,clock)
n=numel(lines); bytes=strlength(lines); next=1; acknowledged=0;
inFlight=zeros(0,1); buffer=''; timer=tic; flush(s,'input');
ackTime=nan(n,1);
while acknowledged<n
    while next<=n && sum(inFlight)+bytes(next)<=hw.rxBufferBytes
        write(s,uint8(char(lines(next))),'uint8');
        inFlight(end+1,1)=bytes(next); next=next+1;
    end
    buffer=[buffer char(readBytes(s))];
    [responses,buffer]=extractLines(buffer);
    for index=1:numel(responses)
        response=strtrim(responses{index});
        if strcmpi(response,'ok')
            assert(~isempty(inFlight),'Bonus:Ack','Received an unexpected acknowledgement.');
            acknowledged=acknowledged+1; ackTime(acknowledged)=toc(clock);
            inFlight(1)=[]; timer=tic;
        elseif ~isempty(response)
            checkController(response);
        end
    end
    if toc(timer)>hw.streamAckTimeout
        error('Bonus:Ack','Drawing stream acknowledgement timed out at line %d.',acknowledged+1);
    end
    pause(0.002);
end
end

% Home the controller and verify its ready state.
function homeRobot(s,hw)


waitState(s,["Idle" "Alarm"],10);
homed=false; lastState=""; lastQ=[]; reply="";
for attempt=1:2
    flush(s,'input'); write(s,uint8(sprintf('$h\r\n')),'uint8');
    reply=""; timer=tic;
    while toc(timer)<1.5
        reply=reply+string(char(readBytes(s)));
        if hasOk(reply)||contains(reply,'error','IgnoreCase',true),break;end
        pause(.02);
    end
    if contains(reply,'error','IgnoreCase',true)
        waitState(s,["Idle" "Alarm"],10);continue
    end
    timer=tic;
    while toc(timer)<hw.homingTimeout
        [lastState,lastQ]=queryStatus(s,1,true);
        if strcmpi(lastState,'Idle')&&~isempty(lastQ)&&max(abs(lastQ))<=1
            homed=true;break
        end
        pause(.15);
    end
    if homed,break;end
end
assert(homed,'Bonus:Homing', ...
    'Homing failed. State: %s, q: %s, reply: %s', ...
    lastState,mat2str(lastQ,4),strtrim(reply));
end

% Wait for the controller to report the requested state.
function waitState(s,wanted,timeout)
timer=tic; state="";
while toc(timer)<timeout
    state=queryStatus(s,.5,true);
    if any(strcmpi(state,wanted)),return;end
    if startsWith(state,"Hold",'IgnoreCase',true)
        error('Bonus:FeedHold','Controller is on hold. Clear the previous motion queue before homing.');
    end
    pause(.1);
end
error('Bonus:ControllerState','Controller was not ready to home. Last state: %s.',state);
end

% Wait for the controller to acknowledge a command.
function waitAck(s,timeout)
buffer=''; timer=tic;
while toc(timer)<timeout
    buffer=[buffer char(readBytes(s))];
    checkController(buffer);
    if ~isempty(regexp(buffer,'(?m)^\s*ok\s*\r?\n','once')), return; end
    pause(0.005);
end
error('Bonus:Ack','Controller acknowledgement timed out.');
end

% Request a status snapshot from the controller.
function [state,q,cartesian]=queryStatus(s,timeout,allowAlarm)
if nargin<3,allowAlarm=false;end
flush(s,'input'); write(s,'?','char'); buffer=''; timer=tic;
while toc(timer)<timeout
    buffer=[buffer char(readBytes(s))];
    if ~allowAlarm,checkController(buffer);end
    frame=regexp(buffer,'<[^>]+>','match','once');
    if ~isempty(frame), [state,q,cartesian]=parseStatus(frame); return; end
    pause(0.005);
end
state=""; q=[]; cartesian=[];
end

% Detect a complete controller acknowledgement.
function tf=hasOk(text)
tf=~isempty(regexp(char(text),'(?m)^\s*ok\s*\r?$','once'));
end

% Decode the controller state and joint readings from a status frame.
function [state,q,cartesian]=parseStatus(text)
state=""; q=[]; cartesian=[];
stateToken=regexp(text,'<([^,>]+),','tokens','once');
angleToken=regexp(text,['Angle\(ABCDXYZ\):' ...
    '([^,>]+),([^,>]+),([^,>]+),([^,>]+),([^,>]+),([^,>]+),([^,>]+)'],'tokens','once');
cartToken=regexp(text,['Cartesian coordinate\(XYZ RxRyRz\):' ...
    '([^,>]+),([^,>]+),([^,>]+),([^,>]+),([^,>]+),([^,>]+)'],'tokens','once');
if ~isempty(stateToken), state=string(stateToken{1}); end
if ~isempty(angleToken)
    values=str2double(angleToken); q=values([5 6 7 1 2 3]);
end
if ~isempty(cartToken), cartesian=str2double(cartToken); end
end

% Split complete serial lines from any partial reply.
function [lines,remainder]=extractLines(buffer)
parts=regexp(buffer,'\r?\n','split');
if endsWith(buffer,newline)||endsWith(buffer,sprintf('\r\n'))
    lines=parts(1:end-1); remainder='';
else
    lines=parts(1:end-1); remainder=parts{end};
end
end

% Raise an error when the controller reports a fault.
function checkController(text)
if contains(string(text),'error','IgnoreCase',true)|| ...
        contains(string(text),'alarm','IgnoreCase',true)
    error('Bonus:Controller','Controller response: %s',text);
end
end

% Read the currently available serial bytes without waiting.
function bytes=readBytes(s)
n=s.NumBytesAvailable;
if n==0,bytes=uint8([]);else,bytes=read(s,n,'uint8');end
end

% Collect controller timing, limits, and hardware settings.
function hw=hardwareConfig(cfg)
hw=struct('rxBufferBytes',120,'streamAckTimeout',5,'moveTimeout',180, ...
    'homingTimeout',40,'recordPeriod',.05,'arrivalToleranceDeg',.6, ...
    'flangeToleranceMm',2, ...
    'drawFeed',cfg.real.drawFeed, ...
    'maximumBlockTurnDeg',8,'drawContourToleranceMm',.25, ...
    'travelToleranceMm',2,'paperToleranceMm',.25, ...
    'tiltToleranceDeg',.5,'normalDrawingToleranceDeg',.25, ...
    'cornerAngleDeg',25,'checkSamples',21);
end

% Choose and validate the command blocks for the physical drawing.
function hardware=buildHardwarePlan(robot,model,r,qDeg,cfg,hw)




n=size(qDeg,1); anchors=[1;n];
changes=find(diff(r.penDown)~=0);
for change=changes(:).'

    anchors(end+1,1)=change+~r.penDown(change);
end
travel=isnan(r.tiltDeg);
changes=find(diff(travel)~=0);
for change=changes(:).'
    anchors(end+1,1)=change+travel(change);
end
for k=2:n-1
    if ~all(r.penDown(k-1:k+1)),continue;end
    before=r.tip(k,:)-r.tip(k-1,:);after=r.tip(k+1,:)-r.tip(k,:);
    if norm(before)<1e-9||norm(after)<1e-9,continue;end
    turn=acosd(max(-1,min(1,dot(before,after)/(norm(before)*norm(after)))));
    if turn>hw.cornerAngleDeg,anchors(end+1,1)=k;end
end
splitRows=unique(anchors); rows=splitRows(1);
for section=1:numel(splitRows)-1
    first=splitRows(section);last=splitRows(section+1);i=first;
    if rows(end)~=first,rows(end+1,1)=first;end
    while i<last
        j=i+1;
        while j<last && blockFits(robot,model,r,qDeg,i,j+1,cfg,hw)
            j=j+1;
        end
        rows(end+1,1)=j; i=j;
    end
end
rows=unique(rows,'stable');
[maxContour,maxPaper,maxTilt,minClearance,maxDrawingTilt]= ...
    planErrors(robot,model,r,qDeg,rows,cfg,hw);
assert(maxContour<=hw.drawContourToleranceMm+1e-9,'Bonus:HardwareContour', ...
    'Reduced hardware path contour error is %.3f mm.',maxContour);
assert(maxPaper<=hw.paperToleranceMm+1e-9,'Bonus:HardwarePaper', ...
    'Reduced hardware path leaves the paper by %.3f mm.',maxPaper);
assert(maxTilt<=cfg.maxPenTiltDeg+hw.tiltToleranceDeg+1e-9,'Bonus:HardwareTilt', ...
    'Reduced hardware path pen tilt is %.2f deg.',maxTilt);
if cfg.penNormal
    assert(maxDrawingTilt<=hw.normalDrawingToleranceDeg+1e-9,'Bonus:NormalDrawingTilt', ...
        'Pen-down tilt is %.2f deg.',maxDrawingTilt);
end
assert(minClearance>=cfg.travelLiftMm/2,'Bonus:HardwareTravel', ...
    'Reduced pen-up path approaches the paper to %.2f mm.',minClearance);
hardware=struct('rows',rows,'anchorReferenceRows',splitRows, ...
    'referenceSamples',n,'commandSamples',numel(rows), ...
    'maxContourErrorMm',maxContour,'maxPaperErrorMm',maxPaper, ...
    'maxTiltDeg',maxTilt,'maxDrawingTiltDeg',maxDrawingTilt,'minimumTravelClearanceMm',minClearance);
fprintf('Hardware plan: %d reference samples -> %d FK-checked commands.\n',n,numel(rows));
end

% Check an interpolated joint block against path and pose limits.
function ok=blockFits(robot,model,r,qDeg,i,j,cfg,hw)
if max(abs(qDeg(j,:)-qDeg(i,:)))>hw.maximumBlockTurnDeg,ok=false;return;end
query=linspace(i,j,hw.checkSamples).';
desired=interp1((i:j).',r.tip(i:j,:),query,'linear');
down=all(r.penDown(i:j)); travelling=all(isnan(r.tiltDeg(i:j)));
tiltLimit=cfg.maxPenTiltDeg+hw.tiltToleranceDeg;
if down&&cfg.penNormal,tiltLimit=hw.normalDrawingToleranceDeg;end
tolerance=hw.travelToleranceMm;
if down,tolerance=hw.drawContourToleranceMm;end
ok=true;
for sample=1:numel(query)
    fraction=(query(sample)-i)/(j-i);
    q=(1-fraction)*qDeg(i,:)+fraction*qDeg(j,:);
    T=getTransform(robot,deg2rad(q)+model.thetaOffsets,model.tcpName);

    tip=1000*T(1:3,4).';
    if norm(tip-desired(sample,:))>tolerance,ok=false;return;end
    height=(tip-cfg.boardCenterMm)*cfg.normal.';
    if down && abs(height)>hw.paperToleranceMm,ok=false;return;end
    if height<minimumHeight(desired(sample,:),travelling,cfg,hw),ok=false;return;end
    if ~travelling
        tilt=acosd(max(-1,min(1,dot(T(1:3,3),cfg.penAxis))));
        if tilt>tiltLimit,ok=false;return;end
    end
end
end

% Measure path, tool-angle, and clearance errors across planned command blocks.
function [maxContour,maxPaper,maxTilt,minClearance,maxDrawingTilt]=planErrors(robot,model,r,qDeg,rows,cfg,hw)
maxContour=0;maxPaper=0;maxTilt=0;minClearance=inf;maxDrawingTilt=0;
for block=1:numel(rows)-1
    i=rows(block);j=rows(block+1);query=linspace(i,j,hw.checkSamples).';
    desired=interp1((i:j).',r.tip(i:j,:),query,'linear');
    down=all(r.penDown(i:j));travelling=all(isnan(r.tiltDeg(i:j)));
    for sample=1:numel(query)
        fraction=(query(sample)-i)/(j-i);
        q=(1-fraction)*qDeg(i,:)+fraction*qDeg(j,:);
        T=getTransform(robot,deg2rad(q)+model.thetaOffsets,model.tcpName);
        tip=1000*T(1:3,4).';height=(tip-cfg.boardCenterMm)*cfg.normal.';
        if down
            maxContour=max(maxContour,norm(tip-desired(sample,:)));
            maxPaper=max(maxPaper,abs(height));
        end
        assert(height>=minimumHeight(desired(sample,:),travelling,cfg,hw)-1e-9, ...
            'Bonus:HardwareClearance','A compressed joint block dips below its required clearance.');
        if travelling,minClearance=min(minClearance,height);end
        if ~travelling
            tilt=acosd(max(-1,min(1,dot(T(1:3,3),cfg.penAxis))));
            maxTilt=max(maxTilt,tilt);
            if down,maxDrawingTilt=max(maxDrawingTilt,tilt);end
        end
    end
end
if isinf(minClearance),minClearance=cfg.travelLiftMm;end
end

% Set the minimum allowable pen height for the current move.
function height=minimumHeight(desired,travelling,cfg,hw)
if travelling
    height=cfg.travelLiftMm/2;
else
    nominal=(desired-cfg.boardCenterMm)*cfg.normal.';
    height=max(-hw.paperToleranceMm,nominal-hw.travelToleranceMm);
end
end

% Export the commanded and measured drawing data and plots.
function saveEvidence(cfg,plan,referenceTrajectory,hardwarePlan,qDeg,planTime,measured,ackTime,elapsed,robot,model,modelToNativeSign)
root=fileparts(mfilename('fullpath')); evidence=fullfile(root,'result');
if ~isfolder(evidence),mkdir(evidence);end
stamp=char(datetime('now','Format','yyyyMMdd_HHmmss'));
prefix=fullfile(evidence,['bonus_mirobot_' stamp]);
assert(~isempty(measured),'Bonus:Feedback','No controller status was recorded.');
[actualTime,ia]=unique(measured(:,1),'stable'); actualQ=measured(ia,3:8);
actualTip=zeros(numel(actualTime),3);
for sample=1:numel(actualTime)
    T=getTransform(robot,deg2rad(actualQ(sample,:).*modelToNativeSign)+model.thetaOffsets,model.tcpName);
    actualTip(sample,:)=1000*T(1:3,4).';
end
plannedVelocity=sampleVelocity(qDeg,planTime);
actualVelocity=sampleVelocity(actualQ,actualTime);
save([prefix '.mat'],'cfg','plan','referenceTrajectory','hardwarePlan','qDeg','planTime','plannedVelocity', ...
    'measured','actualTime','actualQ','actualVelocity','actualTip','ackTime','elapsed','modelToNativeSign');
writetable(array2table([planTime qDeg],'VariableNames', ...
    {'Time_s','J1_deg','J2_deg','J3_deg','J4_deg','J5_deg','J6_deg'}), ...
    [prefix '_commanded_joints.csv']);

labels=compose('J%d',1:6); colours=lines(6);
f=figure('Color','white','Name','Bonus Task VI real Mirobot', ...
    'Position',[40 40 1500 850]); layout=tiledlayout(f,2,2, ...
    'TileSpacing','compact','Padding','compact');
ax=nexttile(layout);hold(ax,'on');
for joint=1:6
    plot(ax,planTime,qDeg(:,joint),'Color',colours(joint,:),'LineWidth',1.2);
    plot(ax,actualTime,actualQ(:,joint),'.','Color',colours(joint,:), ...
        'HandleVisibility','off','MarkerSize',7);
end
decorate(ax,'Angular Positions of All Six Robot Joints over Time','Time (s, nominal plan or controller elapsed)', ...
    'Angle (deg)',labels);
ax=nexttile(layout);hold(ax,'on');
for joint=1:6
    plot(ax,planTime,plannedVelocity(:,joint),'Color',colours(joint,:),'LineWidth',1.1);
    if numel(actualTime)>2
        plot(ax,actualTime,actualVelocity(:,joint),'.','Color',colours(joint,:), ...
            'HandleVisibility','off','MarkerSize',7);
    end
end
decorate(ax,'Angular Velocities of All Six Robot Joints over Time','Time (s, nominal plan or controller elapsed)', ...
    'Velocity (deg/s)',labels);
ax=nexttile(layout);hold(ax,'on');
patch(ax,'Vertices',plan.paperXyz(1:4,:),'Faces',[1 2 3 4], ...
    'FaceColor',[.96 .96 .94],'EdgeColor',[.3 .3 .3],'FaceAlpha',.8, ...
    'DisplayName','Modelled paper');
plot3(ax,referenceTrajectory.tip(:,1),referenceTrajectory.tip(:,2),referenceTrajectory.tip(:,3), ...
    'r--','LineWidth',1,'DisplayName','Simulation reference');
plot3(ax,actualTip(:,1),actualTip(:,2),actualTip(:,3), ...
    'b.','MarkerSize',8,'DisplayName','Tip estimated from controller joints');
grid(ax,'on');axis(ax,'equal');view(ax,135,25);xlabel(ax,'X (mm)'); ...
    ylabel(ax,'Y (mm)');zlabel(ax,'Z (mm)'); ...
    title(ax,'Three-Dimensional Path Traced by the Robot Tip');legend(ax);
ax=nexttile(layout);hold(ax,'on');
rectangle(ax,'Position',[-cfg.paperSizeMm(1)/2,-cfg.paperSizeMm(2)/2,cfg.paperSizeMm], ...
    'FaceColor','white','EdgeColor',[.25 .25 .25]);
for figureIndex=1:4
    strokes=plan.figures(figureIndex).strokesUv;
    for strokeIndex=1:numel(strokes)
        uv=strokes{strokeIndex}; plot(ax,uv(:,1),uv(:,2),'LineWidth',1.5);
    end
end
axis(ax,'equal');grid(ax,'on');xlabel(ax,'Paper u (mm)');ylabel(ax,'Paper v (mm)');
title(ax,'Planned Group B Drawing Paths on the A4 Sheet');
title(layout,'Bonus Task VI — Real Mirobot Drawing Results');
exportgraphics(f,[prefix '_results.png'],'Resolution',300);
end

% Estimate joint velocity from timestamped joint samples.
function velocity=sampleVelocity(q,time)
velocity=zeros(size(q));
if size(q,1)<2,return;end
dt=diff(time); dq=diff(q); valid=dt>1e-6;
segment=zeros(size(dq));segment(valid,:)=dq(valid,:)./dt(valid);
for row=2:size(q,1)
    if valid(row-1),velocity(row,:)=segment(row-1,:);else,velocity(row,:)=velocity(row-1,:);end
end
velocity(1,:)=velocity(2,:);
end

% Set plot labels, grid, and legend.
function decorate(ax,heading,xtext,ytext,labels)
grid(ax,'on');xlabel(ax,xtext);ylabel(ax,ytext);title(ax,heading);
subtitle(ax,'Lines: nominal plan   |   Dots: controller feedback');
legend(ax,labels,'Location','eastoutside');
end

% Release the controller serial connection.
function closeSerial(s)
try
    delete(s);
catch
end
end
