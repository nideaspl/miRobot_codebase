function figureHandles = task2_plot_results(results,cfg,filePrefix)
%TASK2_PLOT_RESULTS Plot and export the three Task II evidence figures.

arguments
    results (1,1) struct
    cfg (1,1) struct = task2_config()
    filePrefix (1,1) string = "task2_offline"
end

if ~isfolder(cfg.evidenceDir)
    mkdir(cfg.evidenceDir);
end

time = results.time;
qDeg = rad2deg(results.q);
qdDeg = rad2deg(results.qd);
tipMm = 1000*results.tipPositions;
colors = lines(6);

figureHandles.positions = figure('Color','white','Name','Task II joint positions');
hold on;
for jointIndex = 1:6
    plot(time,qDeg(:,jointIndex),'LineWidth',1.5, ...
        'Color',colors(jointIndex,:));
end
addWaypointLines(results);
xlabel('Time (s)'); ylabel('Joint angle (deg)');
if isfield(results,'positionSource')
    title("Task II joint positions ("+results.positionSource+")");
else
    title('Task II joint positions: q_0 to q_1 to q_2 to q_0');
end
legend(compose('J%d',1:6),'Location','eastoutside');
grid on; box on;
currentAxes=gca; currentAxes.Toolbar.Visible='off';
exportgraphics(figureHandles.positions,fullfile(cfg.evidenceDir, ...
    filePrefix+"_joint_positions.png"),'Resolution',300);

figureHandles.velocities = figure('Color','white','Name','Task II joint velocities');
hold on;
for jointIndex = 1:6
    plot(time,qdDeg(:,jointIndex),'LineWidth',1.5, ...
        'Color',colors(jointIndex,:));
end
addWaypointLines(results);
xlabel('Time (s)'); ylabel('Joint velocity (deg/s)');
if isfield(results,'velocitySource')
    title("Task II joint velocities ("+results.velocitySource+")");
else
    title('Task II joint velocities');
end
legend(compose('J%d',1:6),'Location','eastoutside');
grid on; box on;
currentAxes=gca; currentAxes.Toolbar.Visible='off';
exportgraphics(figureHandles.velocities,fullfile(cfg.evidenceDir, ...
    filePrefix+"_joint_velocities.png"),'Resolution',300);

figureHandles.tip = figure('Color','white','Name','Task II endpoint trajectory');
plot3(tipMm(:,1),tipMm(:,2),tipMm(:,3),'b-','LineWidth',2);
hold on;
waypointIndices = results.waypointIndices;
scatter3(tipMm(waypointIndices,1),tipMm(waypointIndices,2), ...
    tipMm(waypointIndices,3),55,'r','filled');
for waypointIndex = 1:numel(waypointIndices)
    row = waypointIndices(waypointIndex);
    text(tipMm(row,1),tipMm(row,2),tipMm(row,3), ...
        "  "+results.waypointNames(waypointIndex), ...
        'FontWeight','bold');
end
xlabel('X (mm)'); ylabel('Y (mm)'); zlabel('Z (mm)');
if isfield(results,'positionSource')
    title("Task II frame-6 trajectory ("+results.positionSource+")");
else
    title('Task II frame-6 trajectory without end-effector');
end
grid on; box on; axis equal; view(135,25);
currentAxes=gca; currentAxes.Toolbar.Visible='off';
exportgraphics(figureHandles.tip,fullfile(cfg.evidenceDir, ...
    filePrefix+"_tip_trajectory_3d.png"),'Resolution',300);
end

function addWaypointLines(results)
for waypointIndex = 1:numel(results.waypointTimes)
    xline(results.waypointTimes(waypointIndex),'k:', ...
        results.waypointNames(waypointIndex), ...
        'LabelVerticalAlignment','bottom','HandleVisibility','off');
end
end
