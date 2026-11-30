%% Task I: build, visualise and numerically check the Group 11 model
clear; clc; close all;

% Approximate distance from frame 6 to the centre between the closed
% two-finger-gripper tips, measured along +Z6.
gripperTcpOffsetMm = 67;
tableVariant = "drawn_physical_v2";

evidenceDir = fullfile(fileparts(mfilename('fullpath')),'evidence');
if ~isfolder(evidenceDir)
    mkdir(evidenceDir);
end

[robotNoEE, robotWithEE, model] = build_mirobot_mdh( ...
    gripperTcpOffsetMm,tableVariant);

disp("Model without end-effector");
showdetails(robotNoEE);
disp("Model with two-finger gripper TCP");
showdetails(robotWithEE);

qPhysicalHome = zeros(1,6);
qModelHome = qPhysicalHome + model.thetaOffsets;

% Robotics System Toolbox FK.
T06Toolbox = getTransform(robotNoEE, qModelHome, model.frame6Name);

% Independent multiplication of the six mDH transforms. Agreement checks
% that the parameter order and all fixed zero-angle offsets were entered
% correctly in the rigidBodyTree.
T06Manual = eye(4);
for i = 1:6
    a = model.mdh(i,1);
    alpha = model.mdh(i,2);
    d = model.mdh(i,3);
    theta = model.mdh(i,4) + qPhysicalHome(i);
    T06Manual = T06Manual*localMdh(a, alpha, d, theta);
end
T0TcpToolbox=getTransform(robotWithEE,qModelHome,model.tcpName);
T0TcpManual=T06Manual*localMdh(0,0,gripperTcpOffsetMm/1000,0);

fprintf("Home-position frame-6 translation [mm]: [%8.3f %8.3f %8.3f]\n", ...
    1000*T06Toolbox(1:3,4));
fprintf("Manual/toolbox FK difference: %.3e\n", ...
    norm(T06Manual - T06Toolbox, "fro"));
assert(norm(T06Manual - T06Toolbox, "fro") < 1e-10, ...
    "The manual mDH product does not match rigidBodyTree.");
fprintf("With-gripper manual/toolbox FK difference: %.3e\n", ...
    norm(T0TcpManual-T0TcpToolbox,"fro"));
assert(norm(T0TcpManual-T0TcpToolbox,"fro")<1e-10, ...
    "The seven-row mDH product does not match the gripper TCP model.");

noEEFrames=compose('%d -> %d',(0:5).',(1:6).');
mdhTableNoEE=table(noEEFrames,model.mdhNoEEMmDeg(:,2), ...
    model.mdhNoEEMmDeg(:,1),model.mdhNoEEMmDeg(:,3), ...
    model.thetaDefinitions,'VariableNames', ...
    {'FrameTransform','alpha_prev_deg','a_prev_mm','d_mm','theta'});
withEEFrames=[noEEFrames;"6 -> TCP"];
mdhTableWithEE=table(withEEFrames,model.mdhWithEEMmDeg(:,2), ...
    model.mdhWithEEMmDeg(:,1),model.mdhWithEEMmDeg(:,3), ...
    model.thetaDefinitionsWithEE,'VariableNames', ...
    {'FrameTransform','alpha_prev_deg','a_prev_mm','d_mm','theta'});
writetable(mdhTableNoEE,fullfile(evidenceDir,sprintf( ...
    'task1_mdh_table_without_end_effector_%s.csv',model.tableVariant)));
writetable(mdhTableWithEE,fullfile(evidenceDir,sprintf( ...
    'task1_mdh_table_with_two_finger_gripper_%s.csv',model.tableVariant)));
% Retain the original filename as an alias of the six-joint table.
writetable(mdhTableNoEE,fullfile(evidenceDir,sprintf( ...
    'task1_mdh_table_%s.csv',model.tableVariant)));

figure("Name", "Mirobot mDH frames", "Color", "white");
show(robotNoEE, qModelHome, "Frames", "on", "Collisions", "on", ...
    "Visuals", "off", "PreservePlot", false);
title("Group 11 Mirobot modified-DH frames");
axis equal; view(135,25); grid on;
xlim([-0.05,0.35]); ylim([-0.20,0.20]); zlim([0,0.45]);
text(0,0,0,'  {0}','FontWeight','bold','FontSize',11);
for i = 1:6
    Ti = getTransform(robotNoEE,qModelHome,sprintf('link%d',i));
    pi = Ti(1:3,4);
    text(pi(1),pi(2),pi(3),sprintf('  {%d}',i), ...
        'FontWeight','bold','FontSize',11);
end
exportgraphics(gcf,fullfile(evidenceDir, ...
    sprintf('task1_mdh_frames_%s.png',model.tableVariant)), ...
    'Resolution',300);

figure("Name", "Mirobot collision model", "Color", "white");
show(robotNoEE, qModelHome, "Frames", "off", "Collisions", "on", ...
    "Visuals", "off", "PreservePlot", false);
title("Group 11 Mirobot collision-box model");
axis equal; view(135,25); grid on;
xlim([-0.05,0.35]); ylim([-0.20,0.20]); zlim([0,0.45]);
exportgraphics(gcf,fullfile(evidenceDir, ...
    sprintf('task1_collision_model_no_ee_%s.png',model.tableVariant)), ...
    'Resolution',300);

if ~isnan(gripperTcpOffsetMm)
    figure("Name", "Mirobot with two-finger gripper", "Color", "white");
    show(robotWithEE, qModelHome, "Frames", "on", "Collisions", "on", ...
        "Visuals", "off", "PreservePlot", false);
    title("Group 11 model with measured two-finger gripper TCP");
    axis equal; view(135,25); grid on;
    xlim([-0.05,0.35]); ylim([-0.20,0.20]); zlim([0,0.45]);
    exportgraphics(gcf,fullfile(evidenceDir,sprintf( ...
        'task1_collision_model_two_finger_gripper_%s.png', ...
        model.tableVariant)),'Resolution',300);
else
    fprintf("Two-finger-gripper evidence was not exported because its " + ...
        "frame-6-to-TCP distance has not been measured.\n");
end

% Clean skeleton diagram for the report: all mDH frames remain visible
% without the collision boxes obscuring their axes.
frameFigure = figure("Name","Mirobot joint-frame skeleton","Color","white");
plotFrameSkeleton(robotWithEE,model,qModelHome);
title("Group 11 Mirobot joint frames and two-finger-gripper TCP");
exportgraphics(frameFigure,fullfile(evidenceDir,sprintf( ...
    'task1_joint_frame_skeleton_%s.png',model.tableVariant)), ...
    'Resolution',300);

% A presentation-style solid schematic, matching the requested coloured
% robot appearance rather than showing only a black kinematic skeleton.
solidFigure=figure("Name","Solid Mirobot model with gripper","Color","white");
plotSolidMirobot(robotWithEE,model,qModelHome);
title("Mirobot model with Group 11 two-finger gripper");
exportgraphics(solidFigure,fullfile(evidenceDir,sprintf( ...
    'task1_solid_robot_with_gripper_%s.png',model.tableVariant)), ...
    'Resolution',300);

function A = localMdh(a, alpha, d, theta)
ca = cos(alpha); sa = sin(alpha);
ct = cos(theta); st = sin(theta);
A = [ct,      -st,       0,        a; ...
     st*ca, ct*ca,      -sa,    -d*sa; ...
     st*sa, ct*sa,       ca,     d*ca; ...
        0,     0,         0,         1];
end

function plotFrameSkeleton(robot,model,q)
frameNames=["base",compose("link%d",1:6),string(model.tcpName)];
transforms=repmat(eye(4),1,1,numel(frameNames));
for k=2:numel(frameNames)
    transforms(:,:,k)=getTransform(robot,q,char(frameNames(k)));
end
origins=squeeze(transforms(1:3,4,:)).';

hold on
[groundX,groundY]=meshgrid(linspace(-0.12,0.38,11),linspace(-0.25,0.25,11));
surf(groundX,groundY,zeros(size(groundX)),'FaceColor',[0.70 0.90 0.70], ...
    'FaceAlpha',0.18,'EdgeColor',[0.55 0.75 0.55],'HandleVisibility','off');
plot3(origins(1:7,1),origins(1:7,2),origins(1:7,3),'k-', ...
    'LineWidth',3,'DisplayName','Mirobot skeleton');
plot3(origins(7:8,1),origins(7:8,2),origins(7:8,3),'k--', ...
    'LineWidth',2,'DisplayName','Two-finger gripper TCP');

axisLength=0.035; axisColors=[0.85 0.15 0.15;0.15 0.65 0.20;0.15 0.30 0.90];
for frame=1:numel(frameNames)
    origin=origins(frame,:); rotation=transforms(1:3,1:3,frame);
    for axisIndex=1:3
        vector=axisLength*rotation(:,axisIndex);
        quiver3(origin(1),origin(2),origin(3),vector(1),vector(2),vector(3),0, ...
            'Color',axisColors(axisIndex,:),'LineWidth',1.5, ...
            'MaxHeadSize',0.55,'HandleVisibility','off');
    end
    if frame==1, label='{0}';
    elseif frame<=7, label=sprintf('{%d}',frame-1);
    else, label='TCP';
    end
    text(origin(1),origin(2),origin(3),"  "+label, ...
        'FontWeight','bold','FontSize',10);
end
xlabel('X (m)'); ylabel('Y (m)'); zlabel('Z (m)');
grid on; box on; axis equal; view(135,25)
xlim([-0.12 0.38]); ylim([-0.25 0.25]); zlim([0 0.45]);
legend('Location','northeastoutside');
end

function plotSolidMirobot(robot,model,q)
% Coloured solid schematic generated from the same mDH frame positions.
frameNames=["base",compose("link%d",1:6),string(model.tcpName)];
transforms=repmat(eye(4),1,1,numel(frameNames));
for k=2:numel(frameNames)
    transforms(:,:,k)=getTransform(robot,q,char(frameNames(k)));
end
origins=squeeze(transforms(1:3,4,:)).';

hold on
[groundX,groundY]=meshgrid(linspace(-0.15,0.40,15),linspace(-0.28,0.28,15));
surf(groundX,groundY,zeros(size(groundX)),'FaceColor',[0.72 0.92 0.72], ...
    'FaceAlpha',0.32,'EdgeColor',[0.55 0.78 0.55],'HandleVisibility','off');

linkColours=[0.66 0.20 0.08;0.84 0.34 0.08];
for link=1:6
    drawCylinderBetween(origins(link,:),origins(link+1,:),0.017, ...
        linkColours(1+mod(link,2),:));
end
for joint=1:7
    drawSphere(origins(joint,:),0.021,[0.24 0.28 0.32]);
end

% Simplified two-finger gripper, expressed in the TCP coordinate frame.
Ttcp=transforms(:,:,8);
drawOrientedBox(Ttcp*[eye(3),[0;0;-0.056];0 0 0 1], ...
    [0.052 0.070 0.022],[0.25 0.28 0.31]);
for side=[-1 1]
    drawOrientedBox(Ttcp*[eye(3),[0;side*0.026;-0.024];0 0 0 1], ...
        [0.013 0.013 0.048],[0.80 0.30 0.07]);
end

drawTriad(Ttcp,0.055,true);
xlabel('X (m)'); ylabel('Y (m)'); zlabel('Z (m)');
grid on; box on; axis equal; view(135,25)
xlim([-0.15 0.40]); ylim([-0.28 0.28]); zlim([0 0.48]);
camlight('headlight'); lighting gouraud
end

function drawCylinderBetween(point1,point2,radius,colour)
direction=point2-point1; lengthValue=norm(direction);
if lengthValue<1e-9, return; end
[x,y,z]=cylinder(radius,24); z=z*lengthValue;
rotation=alignZ(direction/lengthValue);
points=rotation*[x(:).';y(:).';z(:).']+point1(:);
x=reshape(points(1,:),size(x)); y=reshape(points(2,:),size(y));
z=reshape(points(3,:),size(z));
surf(x,y,z,'FaceColor',colour,'EdgeColor','none','HandleVisibility','off');
end

function rotation=alignZ(direction)
z=[0;0;1]; direction=direction(:)/norm(direction);
crossVector=cross(z,direction); sineValue=norm(crossVector);
cosineValue=dot(z,direction);
if sineValue<1e-12
    if cosineValue>0, rotation=eye(3); else, rotation=diag([1 -1 -1]); end
    return
end
axisVector=crossVector/sineValue;
skew=[0 -axisVector(3) axisVector(2);axisVector(3) 0 -axisVector(1); ...
    -axisVector(2) axisVector(1) 0];
rotation=eye(3)+skew*sineValue+skew^2*(1-cosineValue);
end

function drawSphere(center,radius,colour)
[x,y,z]=sphere(18);
surf(radius*x+center(1),radius*y+center(2),radius*z+center(3), ...
    'FaceColor',colour,'EdgeColor','none','HandleVisibility','off');
end

function drawOrientedBox(transform,dimensions,colour)
half=dimensions/2;
vertices=[-1 -1 -1;1 -1 -1;1 1 -1;-1 1 -1; ...
          -1 -1  1;1 -1  1;1 1  1;-1 1  1].*half;
vertices=(transform(1:3,1:3)*vertices.'+transform(1:3,4)).';
faces=[1 2 3 4;5 8 7 6;1 5 6 2;2 6 7 3;3 7 8 4;4 8 5 1];
patch('Vertices',vertices,'Faces',faces,'FaceColor',colour, ...
    'EdgeColor','none','HandleVisibility','off');
end

function drawTriad(transform,lengthValue,showLabels)
colours=[0.85 0.12 0.12;0.12 0.65 0.18;0.12 0.28 0.90];
axisNames=['X','Y','Z']; origin=transform(1:3,4);
for axisIndex=1:3
    vector=lengthValue*transform(1:3,axisIndex);
    quiver3(origin(1),origin(2),origin(3),vector(1),vector(2),vector(3),0, ...
        'Color',colours(axisIndex,:),'LineWidth',2.2,'MaxHeadSize',0.5, ...
        'HandleVisibility','off');
    if showLabels
        endpoint=origin+1.12*vector;
        text(endpoint(1),endpoint(2),endpoint(3),axisNames(axisIndex), ...
            'Color',colours(axisIndex,:),'FontWeight','bold','FontSize',11);
    end
end
text(origin(1),origin(2),origin(3),'  TCP','FontWeight','bold');
end
