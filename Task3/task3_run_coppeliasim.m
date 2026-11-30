function task3_run_coppeliasim()
%TASK3_RUN_COPPELIASIM Task III simulation and evidence.
clc;close all; fprintf('CoppeliaSim sequence started.\n');
[cfg,r]=task3_generate_trajectory();
api='F:\MRes\SURG70001\Example code\Example code\Joint control for CoppeliaSim\Example joint control for CoppeliaSim';
addpath(api); jar=fullfile(api,'jeromq-0.5.2.jar');
if ~any(strcmp(javaclasspath('-all'),jar)), javaaddpath(jar); end
c=RemoteAPIClient(); sim=c.require('sim'); h=zeros(1,6);
for j=1:6, h(j)=sim.getObject(sprintf('/Mirobot/joint%d',j)); end
base=sim.getObject('/Mirobot'); tip=sim.getObject('/Mirobot/Mirobot_link7');
if sim.getSimulationState()~=sim.simulation_stopped,sim.stopSimulation();pause(1);end
disableLegacyHardwareBridge(sim,base);
old=zeros(1,6); for j=1:6, old(j)=sim.getJointPosition(h(j)); end
cleanup=onCleanup(@()finish(sim,c,h,old));
c.setStepping(true); sim.startSimulation(); pause(.2);
actual=zeros(size(r.q)); tipP=zeros(size(r.tipPositions)); limits=deg2rad([120 720 5000]);
[TbaseAlign,Tframe6ToTip]=calibrateFrameMapping(c,sim,h,base,tip,limits);
for n=1:200
    for j=1:6, sim.setJointTargetPosition(h(j),r.q(1,j),limits); end
    c.step(true); qa=zeros(1,6);
    for j=1:6, qa(j)=sim.getJointPosition(h(j)); end
    if max(abs(rad2deg(atan2(sin(qa-r.q(1,:)),cos(qa-r.q(1,:))))))<0.25, break; end
end
assert(n<200,'Task3:CoppeliaInitialPose','Could not settle at Task III q0.');
for k=1:size(r.q,1)
    target=min(k+1,size(r.q,1));
    for j=1:6, sim.setJointTargetPosition(h(j),r.q(target,j),limits); end
    if k>1, c.step(true); end
    for j=1:6, actual(k,j)=sim.getJointPosition(h(j)); end
    rawTip=poseToTform(toNumericRow(sim.getObjectPose(tip,base)));
    alignedFrame6=TbaseAlign\rawTip/Tframe6ToTip;
    tipP(k,:)=alignedFrame6(1:3,4).';
end
if ~isfolder(cfg.evidenceDir),mkdir(cfg.evidenceDir);end
save(fullfile(cfg.evidenceDir,'task3_coppeliasim_results.mat'), ...
    'r','actual','tipP','cfg','TbaseAlign','Tframe6ToTip');
maxError=max(abs(rad2deg(atan2(sin(actual-r.q),cos(actual-r.q)))),[],'all');
assert(maxError<1,'Task3:CoppeliaTracking','Joint tracking error %.3f deg exceeds 1 deg.',maxError);
plotSimulation(r,actual,tipP,cfg);
fprintf('CoppeliaSim sequence completed.\n');
end

function [TbaseAlign,Tframe6ToTip]=calibrateFrameMapping(c,sim,h,base,tip,limits)
% Align the CoppeliaSim scene base and link-7 object with the mDH base and
% frame 6. Both transforms are constant and are calibrated at q = 0.
for step=1:200
    for joint=1:6, sim.setJointTargetPosition(h(joint),0,limits); end
    c.step(true); q=zeros(1,6);
    for joint=1:6, q(joint)=sim.getJointPosition(h(joint)); end
    if max(abs(rad2deg(q)))<0.25, break; end
end
assert(step<200,'Task3:CoppeliaCalibration','Could not settle at calibration zero pose.');

modelFrame1=mdhFrameTransform(q,1);
modelFrame2=mdhFrameTransform(q,2);
sceneJoint1=poseToTform(toNumericRow(sim.getObjectPose(h(1),base)));
sceneJoint2=poseToTform(toNumericRow(sim.getObjectPose(h(2),base)));
modelBasis=makeAxisBasis(modelFrame1(1:3,3),modelFrame2(1:3,3));
sceneBasis=makeAxisBasis(sceneJoint1(1:3,3),sceneJoint2(1:3,3));
TbaseAlign=[sceneBasis*modelBasis.',sceneJoint1(1:3,4);0 0 0 1];

modelFrame6=task3_fk_jacobian(q);
sceneTip=poseToTform(toNumericRow(sim.getObjectPose(tip,base)));
Tframe6ToTip=(TbaseAlign*modelFrame6)\sceneTip;
end

function T=mdhFrameTransform(q,lastFrame)
model=task3_mdh_model(); T=eye(4);
for joint=1:lastFrame
    theta=q(joint)+model.offset(joint);
    ca=cos(model.alpha(joint)); sa=sin(model.alpha(joint));
    ct=cos(theta); st=sin(theta);
    A=[ct -st 0 model.a(joint); ...
       st*ca ct*ca -sa -model.d(joint)*sa; ...
       st*sa ct*sa ca model.d(joint)*ca;0 0 0 1];
    T=T*A;
end
end

function basis=makeAxisBasis(firstAxis,secondAxis)
firstAxis=firstAxis/norm(firstAxis);
secondAxis=secondAxis-firstAxis*dot(firstAxis,secondAxis);
secondAxis=secondAxis/norm(secondAxis);
basis=[firstAxis,secondAxis,cross(firstAxis,secondAxis)];
end

function T=poseToTform(pose)
T=eye(4); T(1:3,1:3)=quat2rotm([pose(7),pose(4:6)]);
T(1:3,4)=pose(1:3).';
end

function row=toNumericRow(value)
if iscell(value), row=cell2mat(value); else, row=double(value); end
row=row(:).';
end

function disableLegacyHardwareBridge(sim,baseHandle)
scriptHandle=sim.getScriptAssociatedWithObject(baseHandle);
if scriptHandle<0,return,end
text=string(sim.getScriptStringParam(scriptHandle,sim.scriptstringparam_text));
if contains(text,'sim.serialOpen')||contains(text,'socket')
    sim.setObjectInt32Param(scriptHandle,sim.scriptintparam_enabled,0);
end
end

function finish(sim,c,h,q)
try
    c.setStepping(false); sim.stopSimulation(); pause(.5);
    for joint=1:6, sim.setJointPosition(h(joint),q(joint)); end
catch
end
end

function plotSimulation(r,actual,tip,cfg)
velocity=zeros(size(actual));
for joint=1:6, velocity(:,joint)=gradient(unwrap(actual(:,joint)),r.time); end
labels=compose('J%d',1:6); names=r.waypointNames;
f1=figure('Color','w','Name','Task III simulated positions');
plot(r.time,rad2deg(actual),'LineWidth',1.2); grid on
xlabel('Time (s)'); ylabel('Joint angle (deg)');
title('Task III CoppeliaSim joint positions'); legend(labels,'Location','eastoutside');
addWaypointLines(r.waypointTimes,names);
exportgraphics(f1,fullfile(cfg.evidenceDir,'task3_coppeliasim_positions.png'),'Resolution',300);
f2=figure('Color','w','Name','Task III simulated velocities');
plot(r.time,rad2deg(velocity),'LineWidth',1.2); grid on
xlabel('Time (s)'); ylabel('Joint velocity (deg/s)');
title('Task III CoppeliaSim joint velocities'); legend(labels,'Location','eastoutside');
addWaypointLines(r.waypointTimes,names);
exportgraphics(f2,fullfile(cfg.evidenceDir,'task3_coppeliasim_velocities.png'),'Resolution',300);
f3=figure('Color','w','Name','Task III simulated tip');
plot3(1000*r.desiredPositions(:,1),1000*r.desiredPositions(:,2), ...
    1000*r.desiredPositions(:,3),'r--','LineWidth',1.5, ...
    'DisplayName','Commanded straight-line path'); hold on
plot3(1000*tip(:,1),1000*tip(:,2),1000*tip(:,3),'b-', ...
    'LineWidth',2,'DisplayName','CoppeliaSim frame 6');
waypoints=1000*r.desiredPositions(r.waypointIndices,:);
scatter3(waypoints(:,1),waypoints(:,2),waypoints(:,3),45,'r','filled', ...
    'DisplayName','Waypoints');
grid on; axis equal; view(135,25)
xlabel('X (mm)'); ylabel('Y (mm)'); zlabel('Z (mm)');
title('Task III CoppeliaSim frame-6 trajectory'); legend('Location','best');
exportgraphics(f3,fullfile(cfg.evidenceDir,'task3_coppeliasim_tip.png'),'Resolution',300);
end

function addWaypointLines(times,names)
for k=1:numel(times)
    xline(times(k),'k:',names(k),'HandleVisibility','off', ...
        'LabelVerticalAlignment','bottom');
end
end
