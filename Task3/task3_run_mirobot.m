function task3_run_mirobot()
% Convert the Task 3 Cartesian path to commands and execute it on the robot.







clc; close all; [cfg,r]=task3_generate_trajectory(); hw=hardwareConfig();
plan=buildPlan(r,cfg,hw);
% Run only after the offline motion plan has passed its checks.
runRobot(r,cfg,hw,plan);
end


% Collect controller timing, limits, and hardware settings.
function hw=hardwareConfig()
hw.comPort=8;
hw.jointMaxRate=[3000 1600 3000 6000 6000 9000]/60;
hw.jointAccel=[200 60 90 300 300 500];
hw.firmwareFeed=18;
hw.firstGroupFeed=18;
hw.finalMaxJointTurnDeg=6;
hw.blockLineError=0.15e-3;
hw.maxToolTilt=deg2rad(0.1);
hw.maximumStepDeg=30;
hw.cornerAngleDeg=30;
hw.rxBufferBytes=120; hw.positioningFeed=2000;
hw.prestartApproachDeg=1.0;
hw.prestartFeed=60*hw.firstGroupFeed;
hw.ackTimeout=2; hw.streamAckTimeout=5; hw.homingTimeout=25; hw.moveTimeout=120;
hw.arrivalToleranceDeg=0.6; hw.recordPeriod=0.05;
end


% Build and validate the serial motion plan.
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

% Insert samples where joint-space direction changes too sharply.
function rows=refineTurns(q,rows,firstSample,lastSample,maxTurnDeg)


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

% Select trajectory samples that satisfy the block tolerances.
function rows=chooseBlocks(r,cfg,hw,tol)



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
    rows=[rows legRows(2:end)];
end
rows=rows(:);
end

% Check an interpolated joint block against path and pose limits.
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

% Group motion blocks and set speed and stop behaviour.
function plan=planMotion(r,rows,hw)
qDeg=rad2deg(r.q(rows,:));
dq=diff(qDeg); lengths=vecnorm(dq,2,2);
assert(all(lengths>0),'Task3:Plan','A zero-length geometric block was generated.');
directions=dq./lengths;


waypointPositions=arrayfun(@(x)find(rows==x,1),r.waypointIndices(:));
stopRows=[1;numel(rows)];
for w=2:numel(waypointPositions)-1
    k=waypointPositions(w);
    turn=acosd(max(-1,min(1,dot(directions(k-1,:),directions(k,:)))));
    if turn>hw.cornerAngleDeg
        stopRows(end+1)=k;
    end
end
stopRows=sort(stopRows);


lineQ=qDeg(2:end,:);
lineStopEnd=ismember((2:numel(rows)).',stopRows);
groupEnd=find(lineStopEnd);
groupStart=[1;groupEnd(1:end-1)+1];

Q=qDeg(1,:); V=zeros(0,1);
firstLine=zeros(numel(groupEnd),1); lastLine=firstLine;
for g=1:numel(groupEnd)
    range=groupStart(g):groupEnd(g);
    firstLine(g)=numel(V)+1;
    Q=[Q;lineQ(range,:)];
    feed=hw.firmwareFeed;
    if g==1, feed=hw.firstGroupFeed; end
    V=[V;repmat(feed,numel(range),1)];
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

% Format planned joint targets as controller commands.
function lines=gcodeLines(Q,V)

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

% Measure Cartesian deviation and tool tilt along joint blocks.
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


% Home the robot, send the planned motion, and record feedback.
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
        measured=[measured;statusSample(s,clock,g)];
        ackTime(range)=streamLines(s,plan.lines(range),hw,clock);
        measured=[measured;statusSample(s,clock,g)];
        measured=[measured;recordUntilArrival(s,plan.qDeg(plan.groupLastLine(g)+1,:), ...
            hw,clock,g)];
        fprintf('%s reached.\n',goalName);
    end
    elapsed=toc(clock);
    fprintf('Real-robot sequence completed at P0.\n');

    if ~isfolder(cfg.evidenceDir), mkdir(cfg.evidenceDir); end
    stamp=char(datetime('now','Format','yyyyMMdd_HHmmss'));
    prefix=fullfile(cfg.evidenceDir,['task3_mirobot_' stamp]);
    save([prefix '.mat'],'r','cfg','hw','plan','measured','ackTime','elapsed');
    writePlanCsv([prefix '.csv'],plan.time,plan.qDeg);
    plotResults(plan,measured,r,hw,prefix);
catch err
    try
        write(s,uint8(char(33)),'uint8');
    catch
    end
    closeSerial(s); rethrow(err);
end
end

% Transmit commands while respecting the receive buffer and acknowledgements.
function ackTime=streamLines(s,lines,hw,clock)


n=numel(lines); bytes=strlength(lines); next=1; acked=0;
inFlight=zeros(0,1); ackTime=nan(n,1); buffer=''; lastAck=tic;
flush(s,'input');
while acked<n
    while next<=n && sum(inFlight)+bytes(next)<=hw.rxBufferBytes
        write(s,uint8(char(lines(next))),'uint8');
        inFlight(end+1,1)=bytes(next); next=next+1;
    end
    buffer=[buffer char(readBytes(s))];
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

% Record one timestamped controller status sample.
function row=statusSample(s,clock,group)
sent=toc(clock); [~,q]=queryStatus(s,0.5);
if isempty(q), row=zeros(0,8); else, row=[(sent+toc(clock))/2 group q]; end
end

% Record controller feedback until the group reaches its target.
function measured=recordUntilArrival(s,goal,hw,clock,group)

measured=zeros(0,8); confirmations=0; stage=tic;
while toc(stage)<hw.moveTimeout
    sent=toc(clock); [state,q]=queryStatus(s,0.5);
    if ~isempty(q), measured(end+1,:)=[(sent+toc(clock))/2 group q]; end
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

% Home the controller and verify its ready state.
function homeRobot(s,hw)






flush(s,'input'); write(s,uint8(char(126)),'uint8'); pause(0.15);
waitState(s,["Idle" "Alarm"],10);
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

% Wait for the controller to report the requested state.
function waitState(s,wanted,timeout)


clock=tic;
while toc(clock)<timeout
    state=queryStatus(s,0.5,true);
    if any(strcmpi(state,wanted)), return; end
    pause(0.1);
end
end

% Send one joint-space target to the controller.
function sendJointTarget(s,qDeg,feed,motion)
command=sprintf('M21G90 %s X%.4fY%.4fZ%.4fA%.4fB%.4fC%.4fF%.0f\r\n', ...
    motion,qDeg,feed);
write(s,uint8(command),'uint8');
end

% Wait for the controller to acknowledge a command.
function feedback=waitAck(s,timeout,index)
feedback=""; clock=tic;
while toc(clock)<timeout
    feedback=feedback+string(char(readBytes(s))); checkController(feedback);
    if hasOk(feedback), return; end
    pause(0.005);
end
error('Task3:Ack','No acknowledgement for command %d.',index);
end

% Wait until the robot reports arrival within the joint tolerance.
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

% Request a status snapshot from the controller.
function [state,q,cartesian]=queryStatus(s,timeout,allowAlarm)


if nargin<3, allowAlarm=false; end
flush(s,'input'); write(s,'?','char'); buffer=''; clock=tic;
while toc(clock)<timeout
    buffer=[buffer char(readBytes(s))];
    if ~allowAlarm, checkController(buffer); end
    first=find(buffer=='<',1); last=find(buffer=='>',1,'last');
    if ~isempty(first)&&~isempty(last)&&last>first
        [state,q,cartesian]=parseStatus(buffer(first:last)); return
    end
    pause(0.005);
end
state=""; q=[]; cartesian=[];
end

% Decode the controller state and joint readings from a status frame.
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

% Split complete serial lines from any partial reply.
function [lines,remainder]=extractLines(buffer)
lines={}; remainder=buffer;
while true
    position=find(remainder==newline,1);
    if isempty(position), return; end
    lines{end+1}=remainder(1:position);
    remainder=remainder(position+1:end);
end
end

% Detect a complete controller acknowledgement.
function tf=hasOk(text)
tf=~isempty(regexp(char(text),'(?m)^\s*ok\s*\r?$','once'));
end

% Raise an error when the controller reports a fault.
function checkController(text)
if contains(string(text),'error','IgnoreCase',true)|| ...
        contains(string(text),'alarm','IgnoreCase',true)
    error('Task3:Controller','Controller response: %s',text);
end
end

% Read the currently available serial bytes without waiting.
function bytes=readBytes(s)
n=s.NumBytesAvailable;
if n==0, bytes=uint8([]); else, bytes=read(s,n,'uint8'); end
end

% Export the planned joint commands and timing.
function writePlanCsv(filename,time,qDeg)
writetable(array2table([time qDeg],'VariableNames', ...
    {'Time_s','J1_deg','J2_deg','J3_deg','J4_deg','J5_deg','J6_deg'}),filename);
end

% Plot the recorded motion from the saved log.
function plotResults(plan,measured,r,hw,prefix)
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
title(layout,'Angular Positions and Velocities of All Six Robot Joints');
drawnow; exportgraphics(layout,[prefix '_joints.png'],'Resolution',300); set(f,'Visible','on');

f2=figure('Color','w','Name','Task III tip trajectory','WindowStyle','normal', ...
    'Position',[180 80 950 760],'Visible','off');
ax=axes(f2); hold(ax,'on');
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
mirobot_plot_waypoints(ax,wp,r.waypointNames);
mirobot_tip_plot_view(ax);
legend(ax,'Location','northeastoutside');
drawnow; exportgraphics(f2,[prefix '_tip.png'],'Resolution',300); set(f2,'Visible','on');
end

% Extract measured joint positions and speeds for plotting.
function [time,q,qd]=measuredCurves(measured)



[time,order]=unique(measured(:,1)); q=measured(order,3:8); qd=zeros(size(q));
for j=1:6, qd(:,j)=gradient(q(:,j),time); end
for b=flip(find(diff(time)>3).')
    time=[time(1:b);NaN;time(b+1:end)];
    q=[q(1:b,:);nan(1,6);q(b+1:end,:)]; qd=[qd(1:b,:);nan(1,6);qd(b+1:end,:)];
end
end

% Set plot labels, grid, and legend.
function decorate(ax,titleText,xText,yText,labels)
grid(ax,'on'); box(ax,'on'); title(ax,titleText); xlabel(ax,xText); ylabel(ax,yText);
legend(ax,labels,'Location','eastoutside');
end

% Release the controller serial connection.
function closeSerial(s)
try
    delete(s);
catch
end
end
