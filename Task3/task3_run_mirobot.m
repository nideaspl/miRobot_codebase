function task3_run_mirobot(action)
%TASK3_RUN_MIROBOT Execute the assessed Task III trajectory on the Mirobot.
% Usage: task3_run_mirobot('run')
%
% Assessment compliance: Cartesian samples, Orientation B and every joint
% target come from the separate manual mDH, Jacobian and NR functions.
% The robot receives joint
% targets only (M21 joint mode); no Cartesian controller function is used.
if nargin<1, action='run'; end
assert(strcmp(action,'run'),'Task3:Mode','Only task3_run_mirobot(''run'') is supported.');
clc; close all; [cfg,r]=task3_generate_trajectory(); hw=hardwareConfig();
plan=buildPlan(r,cfg,hw);
runRobot(r,cfg,hw,plan);
end

%% Configuration -----------------------------------------------------------
function hw=hardwareConfig()
hw.comPort=7;
hw.jointMaxRate=[3000 1600 3000 6000 6000 9000]/60; % deg/s, J1..J6
hw.jointAccel=[200 60 90 300 300 500];               % deg/s^2, J1..J6
hw.firmwareFeed=18;            % deg/s, groups P1->P2 and P2->P0
hw.firstGroupFeed=18;          % deg/s, group P0->P1
hw.finalMaxJointTurnDeg=6;     % refine sharper turns only on P2->P0
hw.blockLineError=0.15e-3;     % m, chord tolerance per Cartesian leg
hw.maxToolTilt=deg2rad(0.1);
hw.maximumStepDeg=30;          % maximum joint change in one geometric block
hw.cornerAngleDeg=30;          % joint-space turn treated as a stop (P1, P2)
hw.rxBufferBytes=120; hw.positioningFeed=2000;
hw.prestartApproachDeg=1.0;    % joint-norm distance behind P0 along departure chord
hw.prestartFeed=60*hw.firstGroupFeed; % same target feed before and after initial P0
hw.ackTimeout=2; hw.streamAckTimeout=5; hw.homingTimeout=25; hw.moveTimeout=120;
hw.arrivalToleranceDeg=0.6; hw.recordPeriod=0.05;
end

%% Planning ------------------------------------------------------------------
function plan=buildPlan(r,cfg,hw)
nLeg=numel(r.waypointIndices)-1;
tol=repmat(hw.blockLineError,1,nLeg);
rows=chooseBlocks(r,cfg,hw,tol);
rows=refineTurns(r.q,rows,r.waypointIndices(end-1),r.waypointIndices(end), ...
    hw.finalMaxJointTurnDeg);
plan=planMotion(r,rows,hw);
plan.legTolerance=tol; plan.blockRows=rows;
[plan.lineError,plan.toolTilt]=hardwarePathError(r.q,rows,r.waypointIndices,cfg);
assert(plan.lineError<0.5e-3,'Task3:HardwareLine', ...
    'Joint-mode path deviates %.3f mm from its straight line.',1000*plan.lineError);
assert(plan.toolTilt<=hw.maxToolTilt+1e-9,'Task3:HardwareOrientation', ...
    'Joint-mode path tilts the tool axis by %.3f deg.',rad2deg(plan.toolTilt));
plan.nrTime=r.time; plan.nrQDeg=rad2deg(r.q); plan.nrTip=r.tipPositions;
end

function rows=refineTurns(q,rows,firstSample,lastSample,maxTurnDeg)
% Add only NR samples needed to keep joint-direction changes moderate.
% Sub-chords stay on the same manually solved Cartesian path.
for iteration=1:20
    dq=diff(q(rows,:),1,1);
    u=dq./max(vecnorm(dq,2,2),1e-12);
    turn=zeros(numel(rows)-2,1);
    for k=1:numel(turn)
        turn(k)=acosd(max(-1,min(1,dot(u(k,:),u(k+1,:)))));
    end
    internal=rows(2:end-1);
    eligible=find(internal>firstSample & internal<lastSample & turn>maxTurnDeg);
    if isempty(eligible), return; end
    [~,pick]=max(turn(eligible)); k=eligible(pick)+1;
    leftGap=rows(k)-rows(k-1); rightGap=rows(k+1)-rows(k);
    if max(leftGap,rightGap)<=1, return; end
    if rightGap>=leftGap
        inserted=floor((rows(k)+rows(k+1))/2);
    else
        inserted=floor((rows(k-1)+rows(k))/2);
    end
    rows=sort([rows;inserted]);
end
end

function rows=chooseBlocks(r,cfg,hw,tol)
% Longest joint-linear chords between NR samples that keep the FK-predicted
% tip within tol of the leg's straight line and Orientation B within
% hw.maxToolTilt; then spread the same number evenly along the leg.
rows=1;
for leg=1:numel(r.waypointIndices)-1
    first=r.waypointIndices(leg); last=r.waypointIndices(leg+1);
    a=cfg.positions(leg,:); v=cfg.positions(leg+1,:)-a;
    fits=@(i,j) blockFits(r.q,i,j,a,v,cfg,hw,tol(leg));
    i=first; n=0;
    while i<last
        j=i+1;
        while j<last && fits(i,j+1), j=j+1; end
        n=n+1; i=j;
    end
    samples=first:last;
    arc=[0;cumsum(vecnorm(diff(rad2deg(r.q(samples,:))),2,2))];
    while true
        pick=zeros(1,n-1);
        for m=1:n-1, [~,pick(m)]=min(abs(arc-arc(end)*m/n)); end
        legRows=unique([first samples(pick) last]);
        ok=true;
        for k=1:numel(legRows)-1
            if ~fits(legRows(k),legRows(k+1)), ok=false; break; end
        end
        if ok, break; end
        n=n+1;
    end
    rows=[rows legRows(2:end)]; %#ok<AGROW>
end
rows=rows(:);
end

function ok=blockFits(q,i,j,lineStart,lineVector,cfg,hw,tol)
ok=max(abs(rad2deg(q(j,:)-q(i,:))))<=hw.maximumStepDeg;
for fraction=linspace(0,1,21)
    if ~ok, return; end
    T=task3_fk_jacobian((1-fraction)*q(i,:)+fraction*q(j,:));
    cosine=max(-1,min(1,dot(T(1:3,3),cfg.orientation(:,3))));
    ok=norm(cross(T(1:3,4).'-lineStart,lineVector))/norm(lineVector)<=tol ...
        && acos(cosine)<=hw.maxToolTilt;
end
end

function plan=planMotion(r,rows,hw)
qDeg=rad2deg(r.q(rows,:));
dq=diff(qDeg); lengths=vecnorm(dq,2,2);
assert(all(lengths>0),'Task3:Plan','A zero-length geometric block was generated.');
directions=dq./lengths;

% Stops are the path endpoints and sharp waypoint turns (P1 and P2).
waypointPositions=arrayfun(@(x)find(rows==x,1),r.waypointIndices(:));
stopRows=[1;numel(rows)];
for w=2:numel(waypointPositions)-1
    k=waypointPositions(w);
    turn=acosd(max(-1,min(1,dot(directions(k-1,:),directions(k,:)))));
    if turn>hw.cornerAngleDeg
        stopRows(end+1)=k; %#ok<AGROW>
    end
end
stopRows=sort(stopRows);

% Current hardware strategy: one G01 command per FK-checked geometric block.
lineQ=qDeg(2:end,:);
lineStopEnd=ismember((2:numel(rows)).',stopRows);
groupEnd=find(lineStopEnd);
groupStart=[1;groupEnd(1:end-1)+1];

Q=qDeg(1,:); V=zeros(0,1);
firstLine=zeros(numel(groupEnd),1); lastLine=firstLine;
for g=1:numel(groupEnd)
    range=groupStart(g):groupEnd(g);
    firstLine(g)=numel(V)+1;
    Q=[Q;lineQ(range,:)]; %#ok<AGROW>
    feed=hw.firmwareFeed;
    if g==1, feed=hw.firstGroupFeed; end
    V=[V;repmat(feed,numel(range),1)]; %#ok<AGROW>
    lastLine(g)=numel(V);
end

segmentLength=vecnorm(diff(Q),2,2);
plan.qDeg=Q;
plan.speed=V;
plan.time=[0;cumsum(segmentLength./V)];
plan.groupFirstLine=firstLine;
plan.groupLastLine=lastLine;
plan.groupSize=lastLine-firstLine+1;
plan.jointVelocity=V.*diff(Q)./segmentLength;
plan.lines=gcodeLines(Q,V);
end

function lines=gcodeLines(Q,V)
% Compact modal M21 lines: only changed axis words and changed feeds.
axisNames='XYZABC'; lastWord=strings(1,6); lastFeed="";
lines=strings(numel(V),1);
for k=1:numel(V)
    text="G1";
    for j=1:6
        word=string(sprintf('%s%.2f',axisNames(j),Q(k+1,j)));
        word=regexprep(word,'-0\.00$','0.00');
        if word~=lastWord(j), text=text+word; lastWord(j)=word; end
    end
    feed=60*V(k);
    if feed>=100, feedWord=string(sprintf('F%.0f',feed));
    else, feedWord=string(sprintf('F%.2f',feed)); end
    if feedWord~=lastFeed, text=text+feedWord; lastFeed=feedWord; end
    if text=="G1", text=text+lastWord(1); end
    lines(k)=text+sprintf('\r\n');
end
assert(all(strlength(lines)<120),'Task3:LineLength','A G-code line is too long.');
end

function [maximumError,maximumTilt]=hardwarePathError(q,rows,wp,cfg)
maximumError=0; maximumTilt=0;
for leg=1:numel(wp)-1
    legRows=rows(rows>=wp(leg)&rows<=wp(leg+1));
    lineStart=cfg.positions(leg,:);
    lineVector=cfg.positions(leg+1,:)-lineStart;
    for block=1:numel(legRows)-1
        for fraction=linspace(0,1,11)
            joint=(1-fraction)*q(legRows(block),:)+fraction*q(legRows(block+1),:);
            T=task3_fk_jacobian(joint); position=T(1:3,4).';
            lineError=norm(cross(position-lineStart,lineVector))/norm(lineVector);
            tilt=acos(max(-1,min(1,dot(T(1:3,3),cfg.orientation(:,3)))));
            maximumError=max(maximumError,lineError);
            maximumTilt=max(maximumTilt,tilt);
        end
    end
end
end

%% Hardware execution --------------------------------------------------------
function runRobot(r,cfg,hw,plan)
port=sprintf('COM%d',hw.comPort);
available=string(serialportlist('available'));
assert(any(strcmpi(available,port)),'Task3:Port', ...
    '%s unavailable. Available ports: %s',port,strjoin(available,', '));
s=serialport(port,115200,'Timeout',2); configureTerminator(s,'LF');
cleanup=onCleanup(@()closeSerial(s));
try
    fprintf('Homing started.\n');
    homeRobot(s,hw); fprintf('Homing completed.\n');
    % Approach P0 from behind the first task chord. The home-to-P0 motion
    % otherwise reverses all loaded joints at task start, taking up backlash
    % in one visible jerk. This small pre-task move leaves the assessed path
    % unchanged and makes the final approach and departure share a direction.
    departure=plan.qDeg(2,:)-plan.qDeg(1,:);
    assert(norm(departure)>0,'Task3:Prestart','First departure chord is empty.');
    prestart=plan.qDeg(1,:)-hw.prestartApproachDeg*departure/norm(departure);
    limits=rad2deg(cfg.jointLimits);
    assert(all(prestart>=limits(:,1).' & prestart<=limits(:,2).'), ...
        'Task3:PrestartLimits','Prestart point violates a joint limit.');
    fprintf('Moving to initial P0.\n');
    sendJointTarget(s,prestart,hw.positioningFeed,'G01'); waitAck(s,hw.ackTimeout,-2);
    waitArrival(s,prestart,hw.moveTimeout,hw.arrivalToleranceDeg);
    sendJointTarget(s,plan.qDeg(1,:),hw.prestartFeed,'G01'); waitAck(s,hw.ackTimeout,-1);
    waitArrival(s,plan.qDeg(1,:),hw.moveTimeout,hw.arrivalToleranceDeg);
    fprintf('Initial P0 reached.\n');

    clock=tic; measured=zeros(0,8); ackTime=nan(numel(plan.lines),1);
    destinations=["P1","P2","P0"];
    for g=1:numel(plan.groupFirstLine)
        range=plan.groupFirstLine(g):plan.groupLastLine(g);
        if numel(plan.groupFirstLine)==3
            if g==1, startName="P0"; else, startName=destinations(g-1); end
            goalName=destinations(g);
            fprintf('Moving %s -> %s.\n',startName,goalName);
        else
            goalName="stage "+g;
            fprintf('Motion stage %d/%d started.\n',g,numel(plan.groupFirstLine));
        end
        measured=[measured;statusSample(s,clock,g)]; %#ok<AGROW>
        ackTime(range)=streamLines(s,plan.lines(range),hw,clock);
        measured=[measured;statusSample(s,clock,g)]; %#ok<AGROW>
        measured=[measured;recordUntilArrival(s,plan.qDeg(plan.groupLastLine(g)+1,:), ...
            hw,clock,g)]; %#ok<AGROW>
        fprintf('%s reached.\n',goalName);
    end
    elapsed=toc(clock);
    fprintf('Real-robot sequence completed at P0.\n');

    if ~isfolder(cfg.evidenceDir), mkdir(cfg.evidenceDir); end
    stamp=char(datetime('now','Format','yyyyMMdd_HHmmss'));
    prefix=fullfile(cfg.evidenceDir,['task3_mirobot_' stamp]);
    save([prefix '.mat'],'r','cfg','hw','plan','measured','ackTime','elapsed');
    writePlanCsv([prefix '.csv'],plan.time,plan.qDeg);
    plotResults(plan,measured,r,hw,prefix,'Task III real Mirobot');
catch err
    try
        write(s,uint8(char(33)),'uint8');       % emergency feed hold
    catch
    end
    closeSerial(s); rethrow(err);
end
end

function ackTime=streamLines(s,lines,hw,clock)
% Character-counting flow control: keep the unacknowledged bytes within the
% controller's RX buffer while the firmware executes its queued look-ahead.
n=numel(lines); bytes=strlength(lines); next=1; acked=0;
inFlight=zeros(0,1); ackTime=nan(n,1); buffer=''; lastAck=tic;
flush(s,'input');
while acked<n
    while next<=n && sum(inFlight)+bytes(next)<=hw.rxBufferBytes
        write(s,uint8(char(lines(next))),'uint8');
        inFlight(end+1,1)=bytes(next); next=next+1; %#ok<AGROW>
    end
    buffer=[buffer char(readBytes(s))]; %#ok<AGROW>
    [replies,buffer]=extractLines(buffer);
    for i=1:numel(replies)
        reply=strtrim(replies{i});
        if isempty(reply), continue; end
        if strcmpi(reply,'ok')
            acked=acked+1; ackTime(acked)=toc(clock); inFlight(1)=[]; lastAck=tic;
        else
            checkController(reply);
        end
    end
    if toc(lastAck)>hw.streamAckTimeout
        error('Task3:Ack','No ok for line %d within %.1f s.',acked+1,hw.streamAckTimeout);
    end
    pause(0.002);
end
end

function row=statusSample(s,clock,group)
sent=toc(clock); [~,q]=queryStatus(s,0.5);
if isempty(q), row=zeros(0,8); else, row=[(sent+toc(clock))/2 group q]; end
end

function measured=recordUntilArrival(s,goal,hw,clock,group)
% All lines of the group are queued, so '?' cannot merge into a G-code line.
measured=zeros(0,8); confirmations=0; stage=tic;
while toc(stage)<hw.moveTimeout
    sent=toc(clock); [state,q]=queryStatus(s,0.5);
    if ~isempty(q), measured(end+1,:)=[(sent+toc(clock))/2 group q]; end %#ok<AGROW>
    if strcmpi(state,'Idle')&&~isempty(q)&&all(abs(q-goal)<=hw.arrivalToleranceDeg)
        confirmations=confirmations+1;
        if confirmations>=2, return; end
    else
        confirmations=0;
    end
    pause(hw.recordPeriod);
end
error('Task3:Arrival','Robot did not reach the end of group %d.',group);
end

function homeRobot(s,hw)
% A previous safety catch may have issued feed-hold '!'. Resume with '~',
% then WAIT FOR IDLE: a line left in the controller from an aborted run is
% executed on resume, and '$h' sent during that motion is rejected (run
% 20261123: homing never started, robot stayed Idle near P0). The reply to
% '$h' is read before any status poll (queryStatus flushes the input, which
% previously discarded it); a rejected '$h' is retried once.
flush(s,'input'); write(s,uint8(char(126)),'uint8'); pause(0.15);
waitState(s,["Idle" "Alarm"],10);      % Alarm = not yet homed (normal after power-up)
homed=false; lastState=""; lastQ=[]; reply="";
for attempt=1:2
    flush(s,'input'); write(s,uint8(sprintf('$h\r\n')),'uint8');
    reply=""; t=tic;
    while toc(t)<1.5
        reply=reply+string(char(readBytes(s)));
        if hasOk(reply)||contains(reply,'error','IgnoreCase',true), break; end
        pause(0.02);
    end
    if contains(reply,'error','IgnoreCase',true)
        waitState(s,["Idle" "Alarm"],10); continue
    end
    clock=tic;
    while toc(clock)<hw.homingTimeout
        [lastState,lastQ]=queryStatus(s,1,true);
        if strcmpi(lastState,'Idle')&&~isempty(lastQ)&&max(abs(lastQ))<=1.0
            homed=true; break
        end
        pause(0.15);
    end
    if homed, break; end
end
assert(homed,'Task3:Homing', ...
    ['Homing did not reach Idle near zero. State: %s, q: %s, $h reply: %s. ' ...
    'Power-cycle or reset the controller and run again.'], ...
    lastState,mat2str(lastQ,4),strtrim(reply));
write(s,uint8(sprintf('G01 F2000\r\n')),'uint8'); waitAck(s,hw.ackTimeout,-1);
end

function waitState(s,wanted,timeout)
% Poll until the controller reports one of the wanted states (best effort).
% Used around homing, so an Alarm report is tolerated here.
clock=tic;
while toc(clock)<timeout
    state=queryStatus(s,0.5,true);
    if any(strcmpi(state,wanted)), return; end
    pause(0.1);
end
end

function sendJointTarget(s,qDeg,feed,motion)
command=sprintf('M21G90 %s X%.4fY%.4fZ%.4fA%.4fB%.4fC%.4fF%.0f\r\n', ...
    motion,qDeg,feed);
write(s,uint8(command),'uint8');
end

function feedback=waitAck(s,timeout,index)
feedback=""; clock=tic;
while toc(clock)<timeout
    feedback=feedback+string(char(readBytes(s))); checkController(feedback);
    if hasOk(feedback), return; end
    pause(0.005);
end
error('Task3:Ack','No acknowledgement for command %d.',index);
end

function waitArrival(s,goal,timeout,tolerance)
clock=tic; confirmations=0;
while toc(clock)<timeout
    [state,q]=queryStatus(s,1);
    if strcmpi(state,'Idle')&&~isempty(q)&&all(abs(q-goal)<=tolerance)
        confirmations=confirmations+1;
        if confirmations>=2, return; end
    else
        confirmations=0;
    end
    pause(0.05);
end
error('Task3:Arrival','Robot did not reach the target pose.');
end

function [state,q,cartesian]=queryStatus(s,timeout,allowAlarm)
% allowAlarm: before/during homing the controller legitimately reports
% Alarm (after power-up or reset it stays in Alarm until homed).
if nargin<3, allowAlarm=false; end
flush(s,'input'); write(s,'?','char'); buffer=''; clock=tic;
while toc(clock)<timeout
    buffer=[buffer char(readBytes(s))]; %#ok<AGROW>
    if ~allowAlarm, checkController(buffer); end
    first=find(buffer=='<',1); last=find(buffer=='>',1,'last');
    if ~isempty(first)&&~isempty(last)&&last>first
        [state,q,cartesian]=parseStatus(buffer(first:last)); return
    end
    pause(0.005);
end
state=""; q=[]; cartesian=[];
end

function [state,q,cartesian]=parseStatus(text)
state=""; q=[]; cartesian=[];
token=regexp(char(text),['<([^,>]+),Angle\(ABCDXYZ\):' ...
    '([^,>]+),([^,>]+),([^,>]+),([^,>]+),([^,>]+),([^,>]+),([^,>]+),'],'tokens','once');
if isempty(token), return; end
angles=str2double(token(2:8)); if any(~isfinite(angles)), return; end
state=string(token{1}); q=angles([5 6 7 1 2 3]);
cartToken=regexp(char(text),['Cartesian coordinate\(XYZ RxRyRz\):' ...
    '\s*([-+0-9.eE]+),([-+0-9.eE]+),([-+0-9.eE]+),' ...
    '([-+0-9.eE]+),([-+0-9.eE]+),([-+0-9.eE]+)'],'tokens','once');
if ~isempty(cartToken), cartesian=str2double(cartToken); end
end

function [lines,remainder]=extractLines(buffer)
lines={}; remainder=buffer;
while true
    position=find(remainder==newline,1);
    if isempty(position), return; end
    lines{end+1}=remainder(1:position); %#ok<AGROW>
    remainder=remainder(position+1:end);
end
end

function tf=hasOk(text)
tf=~isempty(regexp(char(text),'(?m)^\s*ok\s*\r?$','once'));
end

function checkController(text)
if contains(string(text),'error','IgnoreCase',true)|| ...
        contains(string(text),'alarm','IgnoreCase',true)
    error('Task3:Controller','Controller response: %s',text);
end
end

function bytes=readBytes(s)
n=s.NumBytesAvailable;
if n==0, bytes=uint8([]); else, bytes=read(s,n,'uint8'); end
end

function writePlanCsv(filename,time,qDeg)
writetable(array2table([time qDeg],'VariableNames', ...
    {'Time_s','J1_deg','J2_deg','J3_deg','J4_deg','J5_deg','J6_deg'}),filename);
end

function plotResults(plan,measured,r,hw,prefix,heading)
colors=lines(6); labels=compose('J%d',1:6);
f=figure('Color','w','Name','Task III joint results','WindowStyle','normal', ...
    'Position',[30 40 1500 860],'Visible','off');
layout=tiledlayout(f,2,2,'TileSpacing','compact','Padding','compact');
ax1=nexttile(layout); hold(ax1,'on');
for j=1:6, plot(ax1,plan.time,plan.qDeg(:,j),'LineWidth',1.25,'Color',colors(j,:)); end
decorate(ax1,'Planned joint positions (hardware timing)','Time (s)','Angle (deg)',labels);
ax2=nexttile(layout); hold(ax2,'on');
nrVelocity=zeros(size(plan.nrQDeg));
for j=1:6
    nrVelocity(:,j)=gradient(plan.nrQDeg(:,j),plan.nrTime);
    plot(ax2,plan.nrTime,nrVelocity(:,j),'LineWidth',1.1,'Color',colors(j,:));
end
yline(ax2,[-1 1]*hw.jointMaxRate(2),'--','Color',colors(2,:),'HandleVisibility','off');
decorate(ax2,'Manual NR reference joint velocities (dashed: J2 limit $115)','Time (s)', ...
    'Velocity (deg/s)',labels);
ax3=nexttile(layout); ax4=nexttile(layout);
[time,q,qd]=measuredCurves(measured);
hold(ax3,'on'); hold(ax4,'on');
for j=1:6
    plot(ax3,time,q(:,j),'LineWidth',1.25,'Color',colors(j,:));
    plot(ax4,time,qd(:,j),'LineWidth',1.25,'Color',colors(j,:));
end
decorate(ax3,'Controller-reported joint positions','Time (s)','Angle (deg)',labels);
decorate(ax4,'Controller-reported joint velocities (unsmoothed)','Time (s)', ...
    'Velocity (deg/s)',labels);
title(layout,heading);
drawnow; exportgraphics(layout,[prefix '_joints.png'],'Resolution',300); set(f,'Visible','on');

f2=figure('Color','w','Name','Task III tip trajectory','WindowStyle','normal', ...
    'Position',[120 80 1500 700],'Visible','off');
tipLayout=tiledlayout(f2,1,2,'TileSpacing','compact','Padding','compact');
ax=nexttile(tipLayout); hold(ax,'on');
plot3(ax,1000*plan.nrTip(:,1),1000*plan.nrTip(:,2),1000*plan.nrTip(:,3), ...
    'b-','LineWidth',2,'DisplayName','NR reference (manual FK)');
if ~isempty(measured)
    measuredTip=zeros(size(measured,1),3);
    for k=1:size(measured,1)
        T=task3_fk_jacobian(deg2rad(measured(k,3:8))); measuredTip(k,:)=T(1:3,4).';
    end
    plot3(ax,1000*measuredTip(:,1),1000*measuredTip(:,2),1000*measuredTip(:,3),'.', ...
        'Color',[0.85 0.33 0.10],'MarkerSize',8, ...
        'DisplayName','Controller-reported joints + manual FK');
end
wp=1000*r.desiredPositions(r.waypointIndices,:);
scatter3(ax,wp(:,1),wp(:,2),wp(:,3),55,'r','filled','DisplayName','Waypoints');
for k=1:size(wp,1), text(ax,wp(k,1),wp(k,2),wp(k,3),"  "+r.waypointNames(k)); end
xlabel(ax,'X (mm)'); ylabel(ax,'Y (mm)'); zlabel(ax,'Z (mm)');
grid(ax,'on'); box(ax,'on'); view(ax,135,25); legend(ax,'Location','best');
xlim(ax,[min(wp(:,1))-20 max(wp(:,1))+20]);
ylim(ax,[min(wp(:,2))-20 max(wp(:,2))+20]);
zlim(ax,[min(wp(:,3))-20 max(wp(:,3))+20]); daspect(ax,[1 1 1]);
title(ax,'3-D frame-6 trajectory');
axClose=nexttile(tipLayout); hold(axClose,'on');
segmentRows=2:4;                       % P1, W1, P2
plot(axClose,wp(segmentRows,2),wp(segmentRows,1),'b-o','LineWidth',2, ...
    'MarkerFaceColor','r','MarkerEdgeColor','r','DisplayName','P_1-W_1-P_2');
plot(axClose,[wp(2,2) wp(4,2)],[wp(2,1) wp(4,1)],'k--','LineWidth',1.2, ...
    'DisplayName','Direct P_1-P_2 line');
for k=segmentRows, text(axClose,wp(k,2),wp(k,1),"  "+r.waypointNames(k)); end
xlabel(axClose,'Y (mm)'); ylabel(axClose,'X (mm)'); grid(axClose,'on'); box(axClose,'on');
xlim(axClose,[-210 10]); ylim(axClose,[145 160]);
title(axClose,'W_1 is 5 mm off the direct P_1-P_2 line');
legend(axClose,'Location','best');
title(tipLayout,'Task III straight-line frame-6 trajectory');
drawnow; exportgraphics(tipLayout,[prefix '_tip.png'],'Resolution',300); set(f2,'Visible','on');
end

function [time,q,qd]=measuredCurves(measured)
% Continuous record: during group loading the arm is at rest and is sampled
% just before and after loading, so no gap needs to be broken. Only a gap
% longer than 3 s (unexpected) is shown as a break.
[time,order]=unique(measured(:,1)); q=measured(order,3:8); qd=zeros(size(q));
for j=1:6, qd(:,j)=gradient(q(:,j),time); end
for b=flip(find(diff(time)>3).')
    time=[time(1:b);NaN;time(b+1:end)];
    q=[q(1:b,:);nan(1,6);q(b+1:end,:)]; qd=[qd(1:b,:);nan(1,6);qd(b+1:end,:)];
end
end

function decorate(ax,titleText,xText,yText,labels)
grid(ax,'on'); box(ax,'on'); title(ax,titleText); xlabel(ax,xText); ylabel(ax,yText);
legend(ax,labels,'Location','eastoutside');
end

function closeSerial(s)
try
    delete(s);
catch
end
end
