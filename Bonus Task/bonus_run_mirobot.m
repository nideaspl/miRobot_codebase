function bonus_run_mirobot()
%BONUS_RUN_MIROBOT Draw the Group B figures on the real Mirobot.
% Uses exactly the joint trajectory verified in bonus_run_simulation: the
% pen-tip path is solved with the Task I mDH model (pen normal to the
% 15-degree board) and streamed in joint mode (M21). This avoids relying
% on the controller's Cartesian tool/RPY conventions, which differ from
% the mDH tool frame, and keeps the arm on the same IK branch as the
% simulation. Samples are ~1 mm apart, so the joint-space interpolation
% between consecutive lines keeps straight strokes straight.
%
% Before running: measure cfg.boardLowEdgeXMm (robot base axis to the low
% edge of the paper) and cfg.penLengthMm in bonus_generate_paths.m, then
% set cfg.real.boardCalibrated and cfg.real.penLengthCalibrated to true.
clc; close all; [cfg,~]=bonus_generate_paths();
assert(cfg.real.boardCalibrated,'Bonus:BoardCalibration', ...
    'Measure boardLowEdgeXMm and set cfg.real.boardCalibrated=true first.');
assert(cfg.real.penLengthCalibrated,'Bonus:PenCalibration', ...
    'Measure penLengthMm and set cfg.real.penLengthCalibrated=true first.');
root=fileparts(mfilename('fullpath')); addpath(fullfile(fileparts(root),'Task1'));
[~,robot,model]=build_mirobot_mdh(cfg.penLengthMm,"drawn_physical_v2");
verifiedFile=fullfile(root,'evidence','bonus_coppeliasim_results.mat');
assert(isfile(verifiedFile),'Bonus:SimulationEvidence', ...
    'Run bonus_run_simulation successfully before the real robot.');
verified=load(verifiedFile);
required={'cfg','plan','tipCommand','penDown','figureId','qPhysical','penTiltDeg'};
assert(all(isfield(verified,required)),'Bonus:SimulationEvidence', ...
    'The CoppeliaSim result is incomplete; rerun bonus_run_simulation.');
assert(abs(verified.cfg.penLengthMm-cfg.penLengthMm)<1e-9 && ...
    abs(verified.cfg.boardLowEdgeXMm-cfg.boardLowEdgeXMm)<1e-9 && ...
    strcmp(string(verified.cfg.layout),string(cfg.layout)), ...
    'Bonus:ConfigurationChanged', ...
    'Pen length, board placement or layout changed after simulation. Rerun the simulation.');
plan=verified.plan;
trajectory=struct('q',verified.qPhysical+model.thetaOffsets, ...
    'tip',verified.tipCommand,'penDown',logical(verified.penDown), ...
    'figureId',verified.figureId,'tiltDeg',verified.penTiltDeg);
figureId=trajectory.figureId;
qDeg=rad2deg(verified.qPhysical);               % exact simulated controller path
assert(size(qDeg,1)==size(trajectory.tip,1),'Bonus:SimulationEvidence', ...
    'Simulation joint and pen-tip histories have different lengths.');
jointLimits=rad2deg(model.jointLimits);
assert(all(qDeg>=jointLimits(:,1).'-1e-6 & qDeg<=jointLimits(:,2).'+1e-6,'all'), ...
    'Bonus:JointLimit','The verified trajectory violates a physical joint limit.');
jointStep=max(abs(diff(qDeg)),[],'all');
assert(jointStep<5,'Bonus:BranchJump', ...
    'The verified trajectory contains a %.2f-degree adjacent joint jump.',jointStep);
hw=hardwareConfig(cfg);
sampleFeed=repmat(cfg.real.drawFeed,size(qDeg,1)-1,1);
sampleFeed(isnan(trajectory.tiltDeg(2:end)))=cfg.real.travelFeed;
distance=vecnorm(diff(qDeg),2,2);
planTime=[0;cumsum(60*distance./sampleFeed)];
% The first move (home -> 25 mm above the star) is a single joint-space
% move; confirm the pen tip stays well above the paper along it.
fraction=linspace(0,1,60).'; clearance=inf;
for k=1:numel(fraction)
    T=getTransform(robot,fraction(k)*trajectory.q(1,:)+(1-fraction(k))*model.thetaOffsets, ...
        model.tcpName);
    clearance=min(clearance,(1000*T(1:3,4).'-cfg.boardCenterMm)*cfg.normal.');
end
assert(clearance>10,'Bonus:Approach', ...
    'Home-to-start move passes %.1f mm above the paper.',clearance);

port=sprintf('COM%d',cfg.real.comPort); available=string(serialportlist('available'));
assert(any(strcmpi(available,port)),'Bonus:Port','%s unavailable. Available: %s', ...
    port,strjoin(available,', '));
s=serialport(port,115200,'Timeout',2); configureTerminator(s,'LF');
cleanup=onCleanup(@()closeSerial(s));
try
    fprintf('Homing started.\n'); homeRobot(s,hw); fprintf('Homing completed.\n');
    approachClock=tic; ackTime=nan(size(qDeg,1)-1,1);
    % Move (pen 25 mm above the paper) to the first sample, then stream.
    fprintf('Moving to drawing start.\n');
    sendJoints(s,qDeg(1,:),cfg.real.travelFeed); waitAck(s,3);
    approach=waitJoints(s,qDeg(1,:),approachClock,0,hw);
    fprintf('Drawing start reached.\n');
    clock=tic; measured=approach(end,:); measured(1)=0;
    % Segments: joint-space travel between figures (fast) and everything
    % near the paper - descend, stroke, lift - (drawing feed).
    travel=isnan(trajectory.tiltDeg);
    segment=cumsum([1;diff(travel)~=0]);
    for block=1:segment(end)
        rows=find(segment==block).';
        rows=rows(rows>1);
        if isempty(rows), continue; end
        stage=max(figureId(rows));
        if stage>0, fprintf('Drawing %s.\n',plan.figures(stage).name); end
        feed=cfg.real.drawFeed; if travel(rows(1)), feed=cfg.real.travelFeed; end
        lines=jointLines(qDeg(rows,:),feed);
        ackTime(rows-1)=streamLines(s,lines,hw,clock);
        measured=[measured;waitJoints(s,qDeg(rows(end),:),clock,stage,hw)]; %#ok<AGROW>
        if stage>0, fprintf('%s completed.\n',plan.figures(stage).name); end
    end
    elapsed=toc(clock);
    saveEvidence(cfg,plan,trajectory,qDeg,planTime,measured,ackTime,elapsed,robot,model);
    fprintf('Bonus drawing sequence completed.\n');
catch errorInfo
    try
        write(s,uint8(char(33)),'uint8');
    catch
    end
    closeSerial(s); rethrow(errorInfo)
end
end

function sendJoints(s,q,feed)
command=sprintf(['M21G90 G01 X%.3fY%.3fZ%.3f' ...
    'A%.3fB%.3fC%.3fF%.0f\r\n'],q,feed);
write(s,uint8(command),'uint8');
end

function lines=jointLines(q,feed)
% Compact modal joint commands. The initial full M21/G90 command selects
% joint mode; subsequent lines contain only axes that changed. Short lines
% let several future targets coexist in the RX/planner buffers, enabling
% the firmware's look-ahead instead of stop-start execution at every point.
axisNames='XYZABC'; previous=nan(1,6); previousFeed=nan;
lines=strings(size(q,1),1);
for index=1:size(q,1)
    text="G1";
    for joint=1:6
        if index==1 || abs(q(index,joint)-previous(joint))>=5e-4
            word=string(sprintf('%s%.3f',axisNames(joint),q(index,joint)));
            word=regexprep(word,'-0\.000$','0.000'); text=text+word;
        end
    end
    if index==1 || feed~=previousFeed, text=text+string(sprintf('F%.0f',feed)); end
    if text=="G1", text=text+string(sprintf('X%.3f',q(index,1))); end
    lines(index)=text+sprintf('\r\n'); previous=q(index,:); previousFeed=feed;
end
assert(all(strlength(lines)<120),'Bonus:LineLength','A G-code line is too long.');
end

function measured=waitJoints(s,goal,clock,stage,hw)
measured=zeros(0,14); confirmations=0; timer=tic;
while toc(timer)<hw.moveTimeout
    [state,q,cartesian]=queryStatus(s,1);
    if ~isempty(q)&&~isempty(cartesian)
        measured(end+1,:)=[toc(clock) stage q cartesian]; %#ok<AGROW>
    end
    if strcmpi(state,'Idle')&&~isempty(q)&&max(abs(q-goal))<0.5
        confirmations=confirmations+1;
        if confirmations>=2, return; end
    else
        confirmations=0;
    end
    pause(hw.recordPeriod);
end
error('Bonus:Arrival','Joint target was not reached.');
end

function ackTime=streamLines(s,lines,hw,clock)
n=numel(lines); bytes=strlength(lines); next=1; acknowledged=0;
inFlight=zeros(0,1); buffer=''; timer=tic; flush(s,'input');
ackTime=nan(n,1);
while acknowledged<n
    while next<=n && sum(inFlight)+bytes(next)<=hw.rxBufferBytes
        write(s,uint8(char(lines(next))),'uint8');
        inFlight(end+1,1)=bytes(next); next=next+1; %#ok<AGROW>
    end
    buffer=[buffer char(readBytes(s))]; %#ok<AGROW>
    [responses,buffer]=extractLines(buffer);
    for index=1:numel(responses)
        response=strtrim(responses{index});
        if strcmpi(response,'ok')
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

function homeRobot(s,hw)
% Recover from a feed hold left by an earlier aborted run, wait until the
% controller is ready, then home. Read the $h reply before status polling,
% because queryStatus flushes stale serial input.
flush(s,'input'); write(s,uint8(char(126)),'uint8'); pause(.15); % '~'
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

function waitState(s,wanted,timeout)
timer=tic;
while toc(timer)<timeout
    state=queryStatus(s,.5,true);
    if any(strcmpi(state,wanted)),return;end
    pause(.1);
end
end

function waitAck(s,timeout)
buffer=''; timer=tic;
while toc(timer)<timeout
    buffer=[buffer char(readBytes(s))]; %#ok<AGROW>
    checkController(buffer);
    if ~isempty(regexp(buffer,'(?m)^\s*ok\s*\r?\n','once')), return; end
    pause(0.005);
end
error('Bonus:Ack','Controller acknowledgement timed out.');
end

function [state,q,cartesian]=queryStatus(s,timeout,allowAlarm)
if nargin<3,allowAlarm=false;end
flush(s,'input'); write(s,'?','char'); buffer=''; timer=tic;
while toc(timer)<timeout
    buffer=[buffer char(readBytes(s))]; %#ok<AGROW>
    if ~allowAlarm,checkController(buffer);end
    frame=regexp(buffer,'<[^>]+>','match','once');
    if ~isempty(frame), [state,q,cartesian]=parseStatus(frame); return; end
    pause(0.005);
end
state=""; q=[]; cartesian=[];
end

function tf=hasOk(text)
tf=~isempty(regexp(char(text),'(?m)^\s*ok\s*\r?$','once'));
end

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

function [lines,remainder]=extractLines(buffer)
parts=regexp(buffer,'\r?\n','split');
if endsWith(buffer,newline)||endsWith(buffer,sprintf('\r\n'))
    lines=parts(1:end-1); remainder='';
else
    lines=parts(1:end-1); remainder=parts{end};
end
end

function checkController(text)
if contains(string(text),'error','IgnoreCase',true)|| ...
        contains(string(text),'alarm','IgnoreCase',true)
    error('Bonus:Controller','Controller response: %s',text);
end
end

function bytes=readBytes(s)
n=s.NumBytesAvailable;
if n==0,bytes=uint8([]);else,bytes=read(s,n,'uint8');end
end

function hw=hardwareConfig(cfg)
hw=struct('rxBufferBytes',120,'streamAckTimeout',5,'moveTimeout',180, ...
    'homingTimeout',40,'recordPeriod',.05,'arrivalToleranceDeg',.6, ...
    'drawFeed',cfg.real.drawFeed,'travelFeed',cfg.real.travelFeed);
end

function saveEvidence(cfg,plan,trajectory,qDeg,planTime,measured,ackTime,elapsed,robot,model)
root=fileparts(mfilename('fullpath')); evidence=fullfile(root,'evidence');
if ~isfolder(evidence),mkdir(evidence);end
stamp=char(datetime('now','Format','yyyyMMdd_HHmmss'));
prefix=fullfile(evidence,['bonus_mirobot_' stamp]);
assert(~isempty(measured),'Bonus:Feedback','No controller status was recorded.');
[actualTime,ia]=unique(measured(:,1),'stable'); actualQ=measured(ia,3:8);
actualTip=zeros(numel(actualTime),3);
for sample=1:numel(actualTime)
    T=getTransform(robot,deg2rad(actualQ(sample,:))+model.thetaOffsets,model.tcpName);
    actualTip(sample,:)=1000*T(1:3,4).';
end
plannedVelocity=sampleVelocity(qDeg,planTime);
actualVelocity=sampleVelocity(actualQ,actualTime);
save([prefix '.mat'],'cfg','plan','trajectory','qDeg','planTime','plannedVelocity', ...
    'measured','actualTime','actualQ','actualVelocity','actualTip','ackTime','elapsed');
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
decorate(ax,'Joint positions (lines: command; dots: controller)','Time (s)', ...
    'Angle (deg)',labels);
ax=nexttile(layout);hold(ax,'on');
for joint=1:6
    plot(ax,planTime,plannedVelocity(:,joint),'Color',colours(joint,:),'LineWidth',1.1);
    if numel(actualTime)>2
        plot(ax,actualTime,actualVelocity(:,joint),'.','Color',colours(joint,:), ...
            'HandleVisibility','off','MarkerSize',7);
    end
end
decorate(ax,'Joint velocities (lines: command; dots: controller)','Time (s)', ...
    'Velocity (deg/s)',labels);
ax=nexttile(layout);hold(ax,'on');
patch(ax,'Vertices',plan.paperXyz(1:4,:),'Faces',[1 2 3 4], ...
    'FaceColor',[.96 .96 .94],'EdgeColor',[.3 .3 .3],'FaceAlpha',.8);
plot3(ax,trajectory.tip(:,1),trajectory.tip(:,2),trajectory.tip(:,3), ...
    'r--','LineWidth',1,'DisplayName','Verified command');
plot3(ax,actualTip(:,1),actualTip(:,2),actualTip(:,3), ...
    'b.-','LineWidth',1,'DisplayName','Controller joints + mDH FK');
grid(ax,'on');axis(ax,'equal');view(ax,135,25);xlabel(ax,'X (mm)'); ...
    ylabel(ax,'Y (mm)');zlabel(ax,'Z (mm)');title(ax,'Pen-tip 3-D trajectory');legend(ax);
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
title(ax,'Required Group B drawing paths');
title(layout,'Bonus Task VI — real Mirobot evidence');
exportgraphics(f,[prefix '_results.png'],'Resolution',300);
end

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

function decorate(ax,heading,xtext,ytext,labels)
grid(ax,'on');xlabel(ax,xtext);ylabel(ax,ytext);title(ax,heading);
legend(ax,labels,'Location','eastoutside');
end

function closeSerial(s)
try
    delete(s);
catch
end
end
