function task2_run_coppeliasim()
% Play the Task 2 joint trajectory in CoppeliaSim and check tracking.


clc; close all; c=localConfig(); trajectory=generateTrajectory(c);
replay=mirobot_coppelia_replay(c.api,c.port,c.dt);
fprintf('Task II: approaching q0 from the scene pose.\n');
replay.moveSmooth(trajectory.q(1,:));
plotFrame=uprightPlotFrame(replay);
n=size(trajectory.q,1); qActual=zeros(n,6); tip=zeros(n,3);
wall=tic;
% Replay one joint sample per step and read back the scene pose.
for k=1:n
    if k>1,replay.apply(trajectory.q(k,:));end
    [qActual(k,:),pose]=replay.read(); tip(k,:)=pose(1:3);
    if any(k==trajectory.waypointIndices)
        fprintf('Task II: %s at %.2f s.\n',trajectory.waypointNames(k==trajectory.waypointIndices),trajectory.time(k));
    end
end
wallSeconds=toc(wall);
qdActual=zeros(n,6);
for j=1:6,qdActual(:,j)=gradient(unwrap(qActual(:,j)),trajectory.time);end
% Check tracking error before exporting results.
errorWrapped=atan2(sin(qActual-trajectory.q),cos(qActual-trajectory.q));
maxError=max(abs(rad2deg(errorWrapped)),[],1);
assert(all(maxError<c.tolerance),'Task2:Tracking','Joint tracking exceeded %.2f deg.',c.tolerance);
clear replay
saveAndPlot(trajectory,qActual,qdActual,tip,wallSeconds,c,plotFrame);
fprintf('CoppeliaSim sequence completed.\n');
end

% Define the task waypoints, limits, and sampling settings.
function c=localConfig()
c.qDeg=[45 0 -45 30 0 0;60 45 30 -45 0 0;-36 -30 0 0 0 0;45 0 -45 30 0 0];
c.q=deg2rad(c.qDeg); c.names=["q_0","q_1","q_2","q_0"];
c.maxVel=deg2rad([25 25 25 30 30 35]); c.maxAcc=deg2rad([40 40 40 50 50 60]);
c.dt=0.05; c.minDuration=4; c.tolerance=0.25; c.port=23000;
c.root=fileparts(mfilename('fullpath')); c.evidence=fullfile(c.root,'result');
c.api=fullfile(c.root,'coppeliasim_api');
end

% Build rest-to-rest quintic segments between joint waypoints.
function r=generateTrajectory(c)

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
    r.time=[r.time;current+t]; r.q=[r.q;q]; r.qd=[r.qd;qd]; r.qdd=[r.qdd;qdd];
    r.segmentId=[r.segmentId;repmat(segment,numel(t),1)];
    current=current+T; indices(end+1)=size(r.q,1);
end
r.segmentDurations=durations; r.waypointIndices=indices(:);
r.waypointTimes=r.time(indices); r.waypointNames=c.names;
assert(max(abs(r.q(indices,:)-c.q),[],'all')<1e-10);
assert(max(abs(r.qd(indices,:)),[],'all')<1e-10);
assert(max(abs(r.qdd(indices,:)),[],'all')<1e-9);
end

% Align the tool-path plot with the upright robot scene.
function frame=uprightPlotFrame(replay)
values=replay.sim.getObjectMatrix(replay.base,replay.sim.handle_world);
if iscell(values),values=cell2mat(values);end
frame=reshape(values,4,3).';
frame(1:2,4)=0;
end

% Save the motion data and export the task plots.
function saveAndPlot(r,qActual,qdActual,tip,wallSeconds,c,plotFrame)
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
save([prefix '_results.mat'],'r','qActual','qdActual','tip','wallSeconds','c','plotFrame');
colors=lines(6); labels=compose('J%d',1:6);
f1=figure('Color','w','Name','Task II simulated positions'); hold on
for j=1:6, plot(time,rad2deg(qActual(:,j)),'LineWidth',1.4,'Color',colors(j,:)); end
addLines(r.waypointTimes,r.waypointNames); grid on; box on
xlabel('Time (s)'); ylabel('Joint angle (deg)'); title('Angular Positions of All Six Robot Joints over Time');
legend(labels,'Location','eastoutside'); exportgraphics(f1,[prefix '_positions.png'],'Resolution',300);
f2=figure('Color','w','Name','Task II commanded velocities'); hold on
for j=1:6, plot(time,rad2deg(commandQd(:,j)),'LineWidth',1.4,'Color',colors(j,:)); end
addLines(r.waypointTimes,r.waypointNames); grid on; box on
xlabel('Time (s)'); ylabel('Joint velocity (deg/s)'); title('Angular Velocities of All Six Robot Joints over Time');
legend(labels,'Location','eastoutside'); exportgraphics(f2,[prefix '_velocities.png'],'Resolution',300);
f3=figure('Color','w','Name','Task II simulated endpoint','Position',[180 80 880 720]);
ax=axes(f3); hold(ax,'on');
xyz=1000*(tip*plotFrame(:,1:3).'+plotFrame(:,4).');
plot3(ax,xyz(:,1),xyz(:,2),xyz(:,3),'b-','LineWidth',2,'DisplayName','Tip trajectory');
idx=r.waypointIndices;
mirobot_plot_waypoints(ax,xyz(idx,:),r.waypointNames);
mirobot_tip_plot_view(ax);
legend(ax,'Location','northeastoutside');
exportgraphics(f3,[prefix '_tip.png'],'Resolution',300);
end

% Mark the waypoint times on the plot.
function addLines(times,names)
for k=1:numel(times), xline(times(k),'k:',names(k),'HandleVisibility','off','LabelVerticalAlignment','bottom'); end
end

