function task3_run_coppeliasim()
% Replay the Task 3 Cartesian trajectory in CoppeliaSim.

clc;close all; fprintf('CoppeliaSim sequence started.\n');
% Use the trajectory that passes continuously through W1.
[cfg,r]=task3_generate_trajectory(true);
api=fullfile(cfg.root,'coppeliasim_api');
replay=mirobot_coppelia_replay(api,23000,cfg.sampleTime);
actual=zeros(size(r.q)); tipP=zeros(size(r.tipPositions));
[TbaseAlign,Tframe6ToTip]=calibrateFrameMapping(replay);
fprintf('Task III: approaching P0 from the scene pose.\n');
replay.moveSmooth(r.q(1,:));
% Replay the joint samples and transform the measured tool positions.
for k=1:size(r.q,1)
    if k>1,replay.apply(r.q(k,:));end
    [actual(k,:),pose]=replay.read();
    rawTip=poseToTform(pose);
    alignedFrame6=TbaseAlign\rawTip/Tframe6ToTip;
    tipP(k,:)=alignedFrame6(1:3,4).';
    if any(k==r.waypointIndices)
        fprintf('Task III: %s at %.2f s.\n',r.waypointNames(k==r.waypointIndices),r.time(k));
    end
end
% Restore the scene and check the replay before saving.
clear replay
maxError=max(abs(rad2deg(atan2(sin(actual-r.q),cos(actual-r.q)))),[],'all');
assert(maxError<1,'Task3:CoppeliaTracking','Joint tracking error %.3f deg exceeds 1 deg.',maxError);
if ~isfolder(cfg.evidenceDir),mkdir(cfg.evidenceDir);end
save(fullfile(cfg.evidenceDir,'task3_coppeliasim_results.mat'), ...
    'r','actual','tipP','cfg','TbaseAlign','Tframe6ToTip');
plotSimulation(r,actual,tipP,cfg);
fprintf('CoppeliaSim sequence completed.\n');
end

% Align the scene base and tool frames with the MDH model.
function [TbaseAlign,Tframe6ToTip]=calibrateFrameMapping(replay)


sim=replay.sim; h=replay.joints; base=replay.base;
[q,tipPose]=replay.read();
modelFrame1=mdhFrameTransform(q,1);
modelFrame2=mdhFrameTransform(q,2);
sceneJoint1=poseToTform(toNumericRow(sim.getObjectPose(h(1),base)));
sceneJoint2=poseToTform(toNumericRow(sim.getObjectPose(h(2),base)));
modelBasis=makeAxisBasis(modelFrame1(1:3,3),modelFrame2(1:3,3));
sceneBasis=makeAxisBasis(sceneJoint1(1:3,3),sceneJoint2(1:3,3));
TbaseAlign=[sceneBasis*modelBasis.',sceneJoint1(1:3,4);0 0 0 1];

modelFrame6=task3_fk_jacobian(q);
sceneTip=poseToTform(tipPose);
Tframe6ToTip=(TbaseAlign*modelFrame6)\sceneTip;
end

% Evaluate the transform up to the requested MDH frame.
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

% Build a coordinate basis from two joint-axis directions.
function basis=makeAxisBasis(firstAxis,secondAxis)
firstAxis=firstAxis/norm(firstAxis);
secondAxis=secondAxis-firstAxis*dot(firstAxis,secondAxis);
secondAxis=secondAxis/norm(secondAxis);
basis=[firstAxis,secondAxis,cross(firstAxis,secondAxis)];
end

% Convert a simulator position and quaternion to a transform.
function T=poseToTform(pose)
T=eye(4); T(1:3,1:3)=quat2rotm([pose(7),pose(4:6)]);
T(1:3,4)=pose(1:3).';
end

% Convert simulator values to a numeric row vector.
function row=toNumericRow(value)
if iscell(value), row=cell2mat(value); else, row=double(value); end
row=row(:).';
end

% Export simulated joint positions, speeds, and tool path.
function plotSimulation(r,actual,tip,cfg)
velocity=zeros(size(actual));
for joint=1:6, velocity(:,joint)=gradient(unwrap(actual(:,joint)),r.time); end
labels=compose('J%d',1:6); names=r.waypointNames;
f1=figure('Color','w','Name','Task III simulated positions');
plot(r.time,rad2deg(actual),'LineWidth',1.2); grid on
xlabel('Time (s)'); ylabel('Joint angle (deg)');
title('Angular Positions of All Six Robot Joints over Time'); legend(labels,'Location','eastoutside');
addWaypointLines(r.waypointTimes,names);
exportgraphics(f1,fullfile(cfg.evidenceDir,'task3_coppeliasim_positions.png'),'Resolution',300);
f2=figure('Color','w','Name','Task III simulated velocities');
plot(r.time,rad2deg(velocity),'LineWidth',1.2); grid on
xlabel('Time (s)'); ylabel('Joint velocity (deg/s)');
title('Angular Velocities of All Six Robot Joints over Time'); legend(labels,'Location','eastoutside');
addWaypointLines(r.waypointTimes,names);
exportgraphics(f2,fullfile(cfg.evidenceDir,'task3_coppeliasim_velocities.png'),'Resolution',300);
f3=figure('Color','w','Name','Task III simulated tip','Position',[180 80 880 720]);
ax=axes(f3); hold(ax,'on');
plot3(ax,1000*tip(:,1),1000*tip(:,2),1000*tip(:,3),'b-', ...
    'LineWidth',2,'DisplayName','CoppeliaSim frame 6');
mirobot_plot_waypoints(ax,1000*tip(r.waypointIndices,:),names,[22 0 -22 -22 22]);
mirobot_tip_plot_view(ax,[0 300;-250 250;0 400]);
legend(ax,'Location','northeastoutside');
exportgraphics(f3,fullfile(cfg.evidenceDir,'task3_coppeliasim_tip.png'),'Resolution',300);
end

% Mark waypoint times on the plots.
function addWaypointLines(times,names)
for k=1:numel(times)
    xline(times(k),'k:',names(k),'HandleVisibility','off', ...
        'LabelVerticalAlignment','bottom');
end
end
