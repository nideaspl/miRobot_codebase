function monitor = task2_live_monitor(monitor,time,q,qd,tipPosition,titleText)
%TASK2_LIVE_MONITOR Update joint and tip plots during robot execution.
% q and qd are in rad and rad/s; tipPosition is in metres.

if isempty(monitor) || ~isfield(monitor,'figure') || ...
        ~isgraphics(monitor.figure)
    colors = lines(6);
    monitor.figure = figure('Color','white','Name',char(titleText));
    layout = tiledlayout(monitor.figure,2,2,'TileSpacing','compact', ...
        'Padding','compact');
    title(layout,titleText);

    positionAxes = nexttile(layout,1);
    hold(positionAxes,'on');
    monitor.positionLines = gobjects(1,6);
    for jointIndex = 1:6
        monitor.positionLines(jointIndex) = animatedline(positionAxes, ...
            'Color',colors(jointIndex,:),'LineWidth',1.2);
    end
    xlabel(positionAxes,'Time (s)');
    ylabel(positionAxes,'Joint angle (deg)');
    title(positionAxes,'Joint positions');
    legend(positionAxes,compose('J%d',1:6),'Location','best');
    grid(positionAxes,'on'); box(positionAxes,'on');

    velocityAxes = nexttile(layout,2);
    hold(velocityAxes,'on');
    monitor.velocityLines = gobjects(1,6);
    for jointIndex = 1:6
        monitor.velocityLines(jointIndex) = animatedline(velocityAxes, ...
            'Color',colors(jointIndex,:),'LineWidth',1.2);
    end
    xlabel(velocityAxes,'Time (s)');
    ylabel(velocityAxes,'Joint velocity (deg/s)');
    title(velocityAxes,'Joint velocities');
    legend(velocityAxes,compose('J%d',1:6),'Location','best');
    grid(velocityAxes,'on'); box(velocityAxes,'on');

    tipAxes = nexttile(layout,[1 2]);
    monitor.tipLine = animatedline(tipAxes,'Color','b','LineWidth',2);
    xlabel(tipAxes,'X (mm)'); ylabel(tipAxes,'Y (mm)');
    zlabel(tipAxes,'Z (mm)');
    title(tipAxes,'Frame-6 trajectory');
    grid(tipAxes,'on'); box(tipAxes,'on'); axis(tipAxes,'equal');
    view(tipAxes,135,25);
end

qDeg = rad2deg(q);
qdDeg = rad2deg(qd);
for jointIndex = 1:6
    addpoints(monitor.positionLines(jointIndex),time,qDeg(jointIndex));
    addpoints(monitor.velocityLines(jointIndex),time,qdDeg(jointIndex));
end
tipMm = 1000*tipPosition;
addpoints(monitor.tipLine,tipMm(1),tipMm(2),tipMm(3));
drawnow limitrate nocallbacks
end
