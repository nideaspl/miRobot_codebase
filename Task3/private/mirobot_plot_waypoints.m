function mirobot_plot_waypoints(ax,points,names,labelOffsetsY)
% Mark and label Cartesian waypoints on a trajectory plot.
if nargin<4, labelOffsetsY=zeros(size(points,1),1); end
ax.SortMethod='childorder';
scatter3(ax,points(:,1),points(:,2),points(:,3),45,'r','filled', ...
    'DisplayName','Waypoints');
[~,indices]=unique(names,'stable');
for k=indices(:).'
    text(ax,points(k,1),points(k,2)+labelOffsetsY(k),points(k,3)+8,names(k), ...
        'Interpreter','tex','FontWeight','bold','HorizontalAlignment','center', ...
        'VerticalAlignment','bottom','BackgroundColor','white','Margin',1);
end
end
