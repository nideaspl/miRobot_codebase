function task2_run_mirobot(action)
%TASK2_RUN_MIROBOT Self-contained Group 11 Task II real-robot program.
% Each leg is one controller-native go_to_axis-equivalent G00 command.
% The Mirobot firmware performs the interpolation; MATLAB does not stream
% hundreds of short G01 segments that repeatedly disturb the motion queue.
% Usage: task2_run_mirobot('run')
if nargin<1, action='run'; end
assert(strcmp(action,'run'),'Task2:Mode', ...
    'Only task2_run_mirobot(''run'') is supported.');
clc; close all; c=localConfig();
ports=string(serialportlist("available")); port=compose("COM%d",c.comPort);
assert(any(strcmpi(ports,port)),'Task2:Port','Required %s unavailable. Available: %s',port,strjoin(ports,', '));
s=serialport(char(port),115200,'Timeout',2); configureTerminator(s,'LF');
cleanup=onCleanup(@() closeSerial(s));
try
    fprintf('Homing started.\n');
    homeRobot(s,c); fprintf('Homing completed.\n');
    fprintf('Moving to initial q0.\n');
    sendMove(s,c.qDeg(1,:),c.feed); waitAck(s,c.ackTimeout,0);
    waitArrival(s,c.qDeg(1,:),c.moveTimeout,c.toleranceDeg);
    fprintf('q0 reached.\n');
    [record,boundaries,raw]=runThreeMoves(s,c);
    saveAndPlot(record,boundaries,raw,c);
    fprintf('Real-robot sequence completed at q0.\n');
catch err
    closeSerial(s); rethrow(err);
end
end

function c=localConfig()
c.qDeg=[45 0 -45 30 0 0;60 45 30 -45 0 0;-36 -30 0 0 0 0;45 0 -45 30 0 0];
c.names=["q_0","q_1","q_2","q_0"];
c.limits=[-110 160;-35 70;-120 60;-180 180;-200 30;-360 360];
c.comPort=7; c.feed=2000; c.ackTimeout=2; c.homingTimeout=25;
c.moveTimeout=120; c.statusPeriod=0.20; c.toleranceDeg=0.5;
c.root=fileparts(mfilename('fullpath')); c.evidence=fullfile(c.root,'evidence');
c.task1=fullfile(fileparts(c.root),'Task1');
assert(all(c.qDeg>=c.limits(:,1).' & c.qDeg<=c.limits(:,2).','all'),'Task2:Limits','Waypoint violates joint limits.');
end

function homeRobot(s,c)
flush(s,'input'); write(s,uint8(sprintf('$h\r\n')),'uint8');
feedback=""; timer=tic; acknowledged=false; started=false;
while toc(timer)<c.homingTimeout
    feedback=feedback+readAvailable(s); checkController(feedback);
    acknowledged=acknowledged||hasOk(feedback);
    started=started||contains(feedback,'homing','IgnoreCase',true);
    if acknowledged&&started, break; end
    pause(0.02);
end
assert(acknowledged&&started,'Task2:HomingAck','Homing acknowledgement missing: %s',feedback);
waitIdle(s,c.homingTimeout);
write(s,uint8(sprintf('G01 F2000\r\n')),'uint8'); waitAck(s,c.ackTimeout,-1);
end

function [record,boundaries,raw]=runThreeMoves(s,c)
timer=tic; [~,q0,frame]=queryStatus(s,1);
assert(~isempty(q0),'Task2:Status','Could not read q0 controller status.');
record=[0 0 q0]; raw=string(frame); boundaries=0;
for waypoint=2:4
    fprintf('Moving %s -> %s.\n',c.names(waypoint-1),c.names(waypoint));
    goal=c.qDeg(waypoint,:); flush(s,'input'); sendMove(s,goal,c.feed);
    acknowledged=false; confirmations=0; stage=tic; nextQuery=0; buffer='';
    while toc(stage)<c.moveTimeout
        if toc(stage)>=nextQuery
            write(s,'?','char'); nextQuery=toc(stage)+c.statusPeriod;
        end
        buffer=[buffer char(readBytes(s))]; %#ok<AGROW>
        checkController(buffer); acknowledged=acknowledged||hasOk(string(buffer));
        [frames,buffer]=takeFrames(buffer);
        for i=1:numel(frames)
            [state,q]=parseStatus(frames{i}); if isempty(q), continue; end
            record(end+1,:)=[toc(timer) waypoint-1 q]; raw(end+1,1)=string(frames{i}); %#ok<AGROW>
            if strcmpi(state,'Idle')&&all(abs(q-goal)<=c.toleranceDeg)
                confirmations=confirmations+1;
            else
                confirmations=0;
            end
        end
        if acknowledged&&confirmations>=2, break; end
        pause(0.005);
    end
    assert(acknowledged&&confirmations>=2,'Task2:MoveTimeout','No confirmed arrival at %s.',c.names(waypoint));
    boundaries(end+1)=toc(timer); %#ok<AGROW>
    fprintf('%s reached.\n',c.names(waypoint));
end
end

function sendMove(s,q,feed)
% This is the exact motion form used by Mirobot_Matlab.go_to_axis:
% M21 selects joint-angle mode, G90 selects absolute targets, and G00 lets
% the controller execute one complete point-to-point move internally.
cmd=sprintf('M21G90 G00 X%.4fY%.4fZ%.4fA%.4fB%.4fC%.4fF%.0f\r\n',q,feed);
write(s,uint8(cmd),'uint8');
end

function waitAck(s,timeout,index)
feedback=""; timer=tic;
while toc(timer)<timeout
    feedback=feedback+readAvailable(s); checkController(feedback);
    if hasOk(feedback), return; end
    pause(0.005);
end
error('Task2:Ack','No ok for command %d. Feedback: %s',index,feedback);
end

function waitIdle(s,timeout)
timer=tic;
while toc(timer)<timeout
    [state,~,~]=queryStatus(s,1); if strcmpi(state,'Idle'), return; end
    pause(0.05);
end
error('Task2:Idle','Controller did not report Idle within %.1f s.',timeout);
end

function waitArrival(s,goal,timeout,tolerance)
timer=tic; confirmations=0;
while toc(timer)<timeout
    [state,q,~]=queryStatus(s,1);
    if strcmpi(state,'Idle')&&~isempty(q)&&all(abs(q-goal)<=tolerance)
        confirmations=confirmations+1; if confirmations>=2, return; end
    else
        confirmations=0;
    end
    pause(0.05);
end
error('Task2:Arrival','Controller did not confirm arrival at q0.');
end

function [state,q,frame]=queryStatus(s,timeout)
flush(s,'input'); write(s,'?','char'); buffer=''; timer=tic;
while toc(timer)<timeout
    buffer=[buffer char(readBytes(s))]; %#ok<AGROW>
    checkController(buffer); [frames,buffer]=takeFrames(buffer);
    if ~isempty(frames), frame=frames{end}; [state,q]=parseStatus(frame); return; end
    pause(0.005);
end
state=""; q=[]; frame=buffer;
end

function [state,q]=parseStatus(text)
state=""; q=[];
tokens=regexp(char(text),['<([^,>]+),Angle\(ABCDXYZ\):' ...
    '([^,>]+),([^,>]+),([^,>]+),([^,>]+),([^,>]+),([^,>]+),([^,>]+),'],'tokens');
if isempty(tokens), return; end
t=tokens{end}; a=str2double(t(2:8)); if any(~isfinite(a)), return; end
state=string(t{1}); q=a([5 6 7 1 2 3]); % XYZABC = physical J1...J6
end

function [frames,remainder]=takeFrames(buffer)
frames={}; remainder=buffer;
while true
    first=find(remainder=='<',1); last=find(remainder=='>',1);
    if isempty(first)||isempty(last)||last<first, return; end
    frames{end+1}=remainder(first:last); %#ok<AGROW>
    remainder=remainder(last+1:end);
end
end

function tf=hasOk(text), tf=~isempty(regexp(char(text),'(?m)^\s*ok\s*\r?\n','once')); end
function checkController(text)
if contains(string(text),'error','IgnoreCase',true)||contains(string(text),'alarm','IgnoreCase',true)
    error('Task2:Controller','Controller response: %s',text);
end
end
function bytes=readBytes(s)
n=s.NumBytesAvailable; if n==0, bytes=uint8([]); else, bytes=read(s,n,'uint8'); end
end
function text=readAvailable(s), text=string(char(readBytes(s))); end

function saveAndPlot(record,boundaries,raw,c)
assert(size(record,1)>=4,'Task2:Samples','Insufficient controller status samples.');
if ~isfolder(c.evidence), mkdir(c.evidence); end
stamp=char(datetime('now','Format','yyyyMMdd_HHmmss'));
prefix=fullfile(c.evidence,['task2_mirobot_' stamp]);
time=record(:,1); qDeg=record(:,3:8); q=deg2rad(qDeg); qd=zeros(size(q));
for j=1:6, qd(:,j)=gradient(q(:,j),time); end
tip=computeTip(q,c);
writetable(array2table(record,'VariableNames', ...
    {'Time_s','Segment','J1_deg','J2_deg','J3_deg','J4_deg','J5_deg','J6_deg'}),[prefix '.csv']);
save([prefix '.mat'],'record','boundaries','raw','q','qd','tip','c');
indices=zeros(4,1); for k=1:4, [~,indices(k)]=min(abs(time-boundaries(k))); end
plotResults(time,q,qd,tip,boundaries,indices,c.names,prefix);
end

function tip=computeTip(q,c)
assert(isfolder(c.task1),'Task2:Task1','Task1 model folder missing.');
addpath(c.task1); [robot,~,model]=build_mirobot_mdh(0,"drawn_physical_v2");
tip=zeros(size(q,1),3);
for k=1:size(q,1)
    T=getTransform(robot,q(k,:)+model.thetaOffsets,model.frame6Name); tip(k,:)=T(1:3,4).';
end
end

function plotResults(t,q,qd,tip,waypointTimes,indices,names,prefix)
colors=lines(6); labels=compose('J%d',1:6);
f1=figure('Color','w','Name','Task II real positions', ...
    'WindowStyle','normal','Visible','off');
ax1=axes('Parent',f1); hold(ax1,'on');
for j=1:6, plot(ax1,t,rad2deg(q(:,j)),'LineWidth',1.4,'Color',colors(j,:)); end
addLines(ax1,waypointTimes,names); grid(ax1,'on'); box(ax1,'on');
xlabel(ax1,'Time (s)'); ylabel(ax1,'Joint angle (deg)');
title(ax1,'Controller-reported joint positions'); legend(ax1,labels,'Location','eastoutside');
drawnow; exportgraphics(ax1,[prefix '_positions.png'],'Resolution',300); set(f1,'Visible','on');

f2=figure('Color','w','Name','Task II real velocities', ...
    'WindowStyle','normal','Visible','off');
ax2=axes('Parent',f2); hold(ax2,'on');
for j=1:6, plot(ax2,t,rad2deg(qd(:,j)),'LineWidth',1.4,'Color',colors(j,:)); end
addLines(ax2,waypointTimes,names); grid(ax2,'on'); box(ax2,'on');
xlabel(ax2,'Time (s)'); ylabel(ax2,'Estimated velocity (deg/s)');
title(ax2,'Velocity estimate from controller status timestamps'); legend(ax2,labels,'Location','eastoutside');
drawnow; exportgraphics(ax2,[prefix '_velocities.png'],'Resolution',300); set(f2,'Visible','on');

f3=figure('Color','w','Name','Task II real endpoint', ...
    'WindowStyle','normal','Visible','off');
ax3=axes('Parent',f3); hold(ax3,'on');
plot3(ax3,1000*tip(:,1),1000*tip(:,2),1000*tip(:,3),'b-','LineWidth',2);
scatter3(ax3,1000*tip(indices,1),1000*tip(indices,2),1000*tip(indices,3),50,'r','filled');
xlabel(ax3,'X (mm)'); ylabel(ax3,'Y (mm)'); zlabel(ax3,'Z (mm)');
grid(ax3,'on'); box(ax3,'on'); axis(ax3,'equal'); view(ax3,135,25)
title(ax3,'Frame-6 path from controller-reported angles');
drawnow; exportgraphics(ax3,[prefix '_tip.png'],'Resolution',300); set(f3,'Visible','on');
end

function addLines(ax,times,names)
for k=1:numel(times)
    xline(ax,times(k),'k:',names(k),'HandleVisibility','off', ...
        'LabelVerticalAlignment','bottom');
end
end

function closeSerial(s)
try
    delete(s);
catch
end
end
