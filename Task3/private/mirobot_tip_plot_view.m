function mirobot_tip_plot_view(ax,axesLimits)
% Frame the trajectory in the same upright coordinate system as the robot.
xlabel(ax,'X (mm)'); ylabel(ax,'Y (mm)'); zlabel(ax,'Height Z (mm)');
title(ax,'Three-Dimensional Path Traced by the Robot Tip');
grid(ax,'on'); box(ax,'on');
if nargin<2
    axis(ax,'tight');
    axesLimits=[xlim(ax);ylim(ax);zlim(ax)];
    axesLimits(3,1)=min(0,axesLimits(3,1));
    margin=max(15,.06*diff(axesLimits,1,2));
    axesLimits=axesLimits+margin*[-1 1];
end
xlim(ax,axesLimits(1,:));
ylim(ax,axesLimits(2,:));
zlim(ax,axesLimits(3,:));
daspect(ax,[1 1 1]);
view(ax,[38 21]);
camup(ax,[0 0 1]);
camproj(ax,'orthographic');
camva(ax,'auto');
end
