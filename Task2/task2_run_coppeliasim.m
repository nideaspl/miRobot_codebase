function task2_run_coppeliasim()
%TASK2_RUN_COPPELIASIM Self-contained Group 11 Task II simulation.
% Open "Mirobot joint space control.ttt" and start the ZeroMQ server first.
clc; close all; c=localConfig(); trajectory=generateTrajectory(c);
fprintf('CoppeliaSim sequence started.\n');
assert(isfolder(c.api),'Task2:API','Remote API folder missing: %s',c.api);
addpath(c.api); jar=fullfile(c.api,'jeromq-0.5.2.jar');
if ~any(strcmp(javaclasspath('-all'),jar)), javaaddpath(jar); end
try
    probe=tcpclient('127.0.0.1',c.port,'Timeout',5); clear probe
catch
    error('Task2:CoppeliaConnection','CoppeliaSim is not reachable on port %d.',c.port);
end
client=RemoteAPIClient(); sim=client.require('sim');
joints=zeros(1,6);
for j=1:6, joints(j)=sim.getObject(sprintf('/Mirobot/joint%d',j)); end
base=sim.getObject('/Mirobot'); tipHandle=sim.getObject(char(c.tipPath));
stopSimulation(sim); disableLegacyBridge(sim,base);
qOriginal=zeros(1,6);
for j=1:6, qOriginal(j)=sim.getJointPosition(joints(j)); end
cleanup=onCleanup(@() restoreScene(sim,client,joints,qOriginal)); %#ok<NASGU>
for j=1:6
    sim.setJointPosition(joints(j),trajectory.q(1,j));
    sim.setJointTargetPosition(joints(j),trajectory.q(1,j));
end
client.setStepping(true); sim.startSimulation(); waitForStart(sim);
settleInitial(client,sim,joints,trajectory.q(1,:),c.motionLimits,8,0.2);
n=size(trajectory.q,1); qActual=zeros(n,6); qdActual=zeros(n,6); tip=zeros(n,3);
wall=tic;
for k=1:n
    target=min(k+1,n);
    for j=1:6
        sim.setJointTargetPosition(joints(j),trajectory.q(target,j),c.motionLimits);
    end
    if k>1, client.step(true); end
    for j=1:6
        qActual(k,j)=sim.getJointPosition(joints(j));
        qdActual(k,j)=sim.getJointVelocity(joints(j));
    end
    pose=numericRow(sim.getObjectPose(tipHandle,base)); tip(k,:)=pose(1:3);
end
wallSeconds=toc(wall);
errorWrapped=atan2(sin(qActual-trajectory.q),cos(qActual-trajectory.q));
maxError=max(abs(rad2deg(errorWrapped)),[],1);
assert(all(maxError<c.tolerance),'Task2:Tracking','Joint tracking exceeded %.2f deg.',c.tolerance);
saveAndPlot(trajectory,qActual,qdActual,tip,wallSeconds,c);
fprintf('CoppeliaSim sequence completed.\n');
end

function c=localConfig()
c.qDeg=[45 0 -45 30 0 0;60 45 30 -45 0 0;-36 -30 0 0 0 0;45 0 -45 30 0 0];
c.q=deg2rad(c.qDeg); c.names=["q_0","q_1","q_2","q_0"];
c.maxVel=deg2rad([25 25 25 30 30 35]); c.maxAcc=deg2rad([40 40 40 50 50 60]);
c.dt=0.05; c.minDuration=4; c.motionLimits=deg2rad([120 720 5000]); c.tolerance=0.25;
c.tipPath="/Mirobot/Mirobot_link7"; c.port=23000;
c.root=fileparts(mfilename('fullpath')); c.evidence=fullfile(c.root,'evidence');
c.api=fullfile('F:','MRes','SURG70001','Example code','Example code', ...
    'Joint control for CoppeliaSim','Example joint control for CoppeliaSim');
end

function r=generateTrajectory(c)
% Rest-to-rest quintic: position, velocity and acceleration are continuous.
r.time=[]; r.q=[]; r.qd=[]; r.qdd=[]; r.segmentId=[];
durations=zeros(3,1); indices=1; current=0;
for segment=1:3
    delta=abs(c.q(segment+1,:)-c.q(segment,:));
    T=max([c.minDuration,max(1.875*delta./c.maxVel), ...
        max(sqrt((10/sqrt(3))*delta./c.maxAcc))]);
    T=ceil(T/0.1)*0.1; durations(segment)=T;
    t=(0:c.dt:T).'; if abs(t(end)-T)>1e-10, t(end+1)=T; end
    u=t/T; s=10*u.^3-15*u.^4+6*u.^5;
    sd=(30*u.^2-60*u.^3+30*u.^4)/T;
    sdd=(60*u-180*u.^2+120*u.^3)/T^2;
    dq=c.q(segment+1,:)-c.q(segment,:);
    q=c.q(segment,:)+s.*dq; qd=sd.*dq; qdd=sdd.*dq;
    if segment>1, t=t(2:end); q=q(2:end,:); qd=qd(2:end,:); qdd=qdd(2:end,:); end
    r.time=[r.time;current+t]; r.q=[r.q;q]; r.qd=[r.qd;qd]; r.qdd=[r.qdd;qdd]; %#ok<AGROW>
    r.segmentId=[r.segmentId;repmat(segment,numel(t),1)]; %#ok<AGROW>
    current=current+T; indices(end+1)=size(r.q,1); %#ok<AGROW>
end
r.segmentDurations=durations; r.waypointIndices=indices(:);
r.waypointTimes=r.time(indices); r.waypointNames=c.names;
assert(max(abs(r.q(indices,:)-c.q),[],'all')<1e-10);
assert(max(abs(r.qd(indices,:)),[],'all')<1e-10);
assert(max(abs(r.qdd(indices,:)),[],'all')<1e-9);
end

function saveAndPlot(r,qActual,qdActual,tip,wallSeconds,c)
if ~isfolder(c.evidence), mkdir(c.evidence); end
prefix=fullfile(c.evidence,'task2_coppeliasim');
time=r.time; commandQ=r.q; commandQd=r.qd;
T=table(time,r.segmentId,rad2deg(commandQ(:,1)),rad2deg(commandQ(:,2)), ...
    rad2deg(commandQ(:,3)),rad2deg(commandQ(:,4)),rad2deg(commandQ(:,5)),rad2deg(commandQ(:,6)), ...
    rad2deg(qActual(:,1)),rad2deg(qActual(:,2)),rad2deg(qActual(:,3)), ...
    rad2deg(qActual(:,4)),rad2deg(qActual(:,5)),rad2deg(qActual(:,6)), ...
    'VariableNames',{'Time_s','Segment','Command_J1_deg','Command_J2_deg','Command_J3_deg', ...
    'Command_J4_deg','Command_J5_deg','Command_J6_deg','Actual_J1_deg','Actual_J2_deg', ...
    'Actual_J3_deg','Actual_J4_deg','Actual_J5_deg','Actual_J6_deg'});
writetable(T,[prefix '_validation.csv']);
save([prefix '_results.mat'],'r','qActual','qdActual','tip','wallSeconds','c');
colors=lines(6); labels=compose('J%d',1:6);
f1=figure('Color','w','Name','Task II simulated positions'); hold on
for j=1:6, plot(time,rad2deg(qActual(:,j)),'LineWidth',1.4,'Color',colors(j,:)); end
addLines(r.waypointTimes,r.waypointNames); grid on; box on
xlabel('Time (s)'); ylabel('Joint angle (deg)'); title('CoppeliaSim measured joint positions');
legend(labels,'Location','eastoutside'); exportgraphics(f1,[prefix '_positions.png'],'Resolution',300);
f2=figure('Color','w','Name','Task II commanded velocities'); hold on
for j=1:6, plot(time,rad2deg(commandQd(:,j)),'LineWidth',1.4,'Color',colors(j,:)); end
addLines(r.waypointTimes,r.waypointNames); grid on; box on
xlabel('Time (s)'); ylabel('Joint velocity (deg/s)'); title('Analytical quintic command velocities');
legend(labels,'Location','eastoutside'); exportgraphics(f2,[prefix '_velocities.png'],'Resolution',300);
f3=figure('Color','w','Name','Task II simulated endpoint');
plot3(1000*tip(:,1),1000*tip(:,2),1000*tip(:,3),'b-','LineWidth',2); hold on
idx=r.waypointIndices; scatter3(1000*tip(idx,1),1000*tip(idx,2),1000*tip(idx,3),50,'r','filled');
xlabel('X (mm)'); ylabel('Y (mm)'); zlabel('Z (mm)'); grid on; box on; axis equal; view(135,25)
title('CoppeliaSim frame-6 trajectory'); exportgraphics(f3,[prefix '_tip.png'],'Resolution',300);
end

function addLines(times,names)
for k=1:numel(times), xline(times(k),'k:',names(k),'HandleVisibility','off','LabelVerticalAlignment','bottom'); end
end

function disableLegacyBridge(sim,base)
script=sim.getScriptAssociatedWithObject(base); if script<0, return; end
text=sim.getScriptStringParam(script,sim.scriptstringparam_text);
if contains(string(text),'sim.serialOpen')
    sim.setObjectInt32Param(script,sim.scriptintparam_enabled,0);
end
end

function stopSimulation(sim)
if sim.getSimulationState()==sim.simulation_stopped, return; end
sim.stopSimulation(); timer=tic;
while sim.getSimulationState()~=sim.simulation_stopped
    assert(toc(timer)<5,'Task2:CoppeliaStop','Simulation did not stop.'); pause(0.05);
end
end

function waitForStart(sim)
timer=tic;
while sim.getSimulationState()==sim.simulation_stopped
    assert(toc(timer)<5,'Task2:CoppeliaStart','Simulation did not start.'); pause(0.05);
end
end

function settleInitial(client,sim,joints,target,limits,timeout,toleranceDeg)
for k=1:ceil(timeout/sim.getSimulationTimeStep())
    for j=1:6
        if k==1, sim.setJointPosition(joints(j),target(j)); end
        sim.setJointTargetPosition(joints(j),target(j),limits);
    end
    client.step(true); actual=zeros(1,6);
    for j=1:6, actual(j)=sim.getJointPosition(joints(j)); end
    e=atan2(sin(actual-target),cos(actual-target)); if max(abs(rad2deg(e)))<toleranceDeg, return; end
end
error('Task2:InitialPose','CoppeliaSim did not settle at q0.');
end

function restoreScene(sim,client,joints,qOriginal)
try
    client.setStepping(false); stopSimulation(sim);
    for j=1:6
        sim.setJointPosition(joints(j),qOriginal(j)); sim.setJointTargetPosition(joints(j),qOriginal(j));
    end
catch err
    warning(err.identifier,'%s',err.message);
end
end

function row=numericRow(value)
if iscell(value), row=cell2mat(value); else, row=double(value); end
row=row(:).';
end
