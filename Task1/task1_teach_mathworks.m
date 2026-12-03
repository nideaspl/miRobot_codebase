function task1_teach_mathworks()
% Open the MathWorks joint teaching interface for the Mirobot model.



[~,robot,model]=build_mirobot_mdh(67,"hardware");
limits=model.jointLimitsDeg;

% Create the joint controls and the robot display.
window=figure('Name','Task I Mirobot teach pendant', ...
    'NumberTitle','off','Color','white','Position',[100 100 1250 760]);
controls=uipanel('Parent',window,'Title','Teach','FontWeight','bold', ...
    'Units','normalized','Position',[0.015 0.04 0.25 0.92]);
robotAxes=axes('Parent',window,'Units','normalized', ...
    'Position',[0.32 0.10 0.65 0.82]);

% Add the Cartesian position and orientation readout.
poseLabels={'X (mm)','Y (mm)','Z (mm)','Roll (deg)','Pitch (deg)','Yaw (deg)'};
poseValues=gobjects(6,1);
for item=1:6
    rowY=0.94-(item-1)*0.045;
    uicontrol(controls,'Style','text','String',poseLabels{item}, ...
        'Units','normalized','HorizontalAlignment','left', ...
        'BackgroundColor',get(controls,'BackgroundColor'), ...
        'Position',[0.06 rowY 0.42 0.035]);
    poseValues(item)=uicontrol(controls,'Style','text','String','0.000', ...
        'Units','normalized','HorizontalAlignment','right', ...
        'FontWeight','bold','BackgroundColor',[0.90 0.96 1.00], ...
        'Position',[0.50 rowY 0.42 0.035]);
end

% Bind each slider and edit box to one joint.
sliders=gobjects(6,1); jointValues=gobjects(6,1);
for joint=1:6
    rowY=0.62-(joint-1)*0.085;
    uicontrol(controls,'Style','text','String',sprintf('J%d',joint), ...
        'Units','normalized','FontWeight','bold', ...
        'BackgroundColor',get(controls,'BackgroundColor'), ...
        'Position',[0.03 rowY 0.10 0.045]);
    sliders(joint)=uicontrol(controls,'Style','slider', ...
        'Min',limits(joint,1),'Max',limits(joint,2),'Value',0, ...
        'Units','normalized','Position',[0.14 rowY 0.57 0.045], ...
        'Callback',@(source,~)sliderChanged(joint,source));
    jointValues(joint)=uicontrol(controls,'Style','edit','String','0.0', ...
        'Units','normalized','Position',[0.74 rowY 0.20 0.047], ...
        'Callback',@(source,~)editChanged(joint,source));
end

showFrames=uicontrol(controls,'Style','checkbox','String','Show all frames', ...
    'Value',0,'Units','normalized','Position',[0.08 0.075 0.46 0.05], ...
    'Callback',@(~,~)updateRobot());
uicontrol(controls,'Style','pushbutton','String','Home', ...
    'FontWeight','bold','Units','normalized','Position',[0.58 0.07 0.32 0.06], ...
    'Callback',@(~,~)resetHome());

updateRobot();

    % Apply a slider change to the selected joint.
    function sliderChanged(joint,source)
        set(jointValues(joint),'String',sprintf('%.1f',source.Value));
        updateRobot();
    end

    % Validate and apply an edited joint angle.
    function editChanged(joint,source)
        value=str2double(source.String);
        if ~isfinite(value), value=sliders(joint).Value; end
        value=min(max(value,limits(joint,1)),limits(joint,2));
        sliders(joint).Value=value; source.String=sprintf('%.1f',value);
        updateRobot();
    end

    % Return all joints to the model home pose.
    function resetHome()
        for index=1:6
            sliders(index).Value=0; jointValues(index).String='0.0';
        end
        updateRobot();
    end

    % Refresh the teaching display and end-effector readout.
    function updateRobot()
        qPhysical=arrayfun(@(slider)slider.Value,sliders).';
        qModel=deg2rad(qPhysical)+model.thetaOffsets;
        if showFrames.Value, frameSetting='on'; else, frameSetting='off'; end
        cla(robotAxes);
        show(robot,qModel,'Parent',robotAxes,'Frames',frameSetting, ...
            'Collisions','on','Visuals','off','PreservePlot',false);
        hold(robotAxes,'on');
        [groundX,groundY]=meshgrid(linspace(-0.15,0.40,13), ...
            linspace(-0.28,0.28,13));
        surf(robotAxes,groundX,groundY,zeros(size(groundX)), ...
            'FaceColor',[0.72 0.92 0.72],'FaceAlpha',0.22, ...
            'EdgeColor',[0.55 0.78 0.55],'HandleVisibility','off');
        hold(robotAxes,'off');
        axis(robotAxes,'equal'); grid(robotAxes,'on'); box(robotAxes,'on');
        view(robotAxes,135,25); xlim(robotAxes,[-0.15 0.40]);
        ylim(robotAxes,[-0.28 0.28]); zlim(robotAxes,[0 0.48]);
        xlabel(robotAxes,'X (m)'); ylabel(robotAxes,'Y (m)'); zlabel(robotAxes,'Z (m)');
        title(robotAxes,'Mirobot with two-finger gripper');

        transform=getTransform(robot,qModel,model.tcpName);
        position=1000*transform(1:3,4);
        rpy=rad2deg(rotm2eul(transform(1:3,1:3),'XYZ')).';
        values=[position;rpy];
        for index=1:6, poseValues(index).String=sprintf('%.3f',values(index)); end
        drawnow limitrate
    end
end
