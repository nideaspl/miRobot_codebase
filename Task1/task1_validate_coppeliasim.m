%% Task I: compare the mDH forward kinematics with CoppeliaSim
% Before running:
% 1. Open the Mirobot scene in CoppeliaSim.
% 2. Ensure the ZeroMQ Remote API add-on is running on port 23000.
% 3. Add the course Remote API MATLAB folder to the MATLAB path.
clear; clc;
tableVariant = "drawn_physical_v2";

remoteApiFolder = ...
    "F:\MRes\SURG70001\Example code\Example code\" + ...
    "Joint control for CoppeliaSim\Example joint control for CoppeliaSim";
addpath(remoteApiFolder);

[robotNoEE, ~, model] = build_mirobot_mdh(0,tableVariant);

host = "127.0.0.1";
port = 23000;
try
    probe = tcpclient(host, port, "Timeout", 5);
    assert(~isempty(probe));
    clear probe
catch
    error("CoppeliaSim is not reachable at %s:%d.", host, port);
end

client = RemoteAPIClient();
sim = client.require("sim");

jointPaths = compose("/Mirobot/joint%d", 1:6);
jointHandles = zeros(1,6);
for i = 1:6
    jointHandles(i) = sim.getObject(jointPaths(i));
end
baseHandle = sim.getObject("/Mirobot");
% `/Mirobot/Tip` is at the vacuum-gripper tip in the supplied scene. Task I
% without an end-effector should instead be checked against the link-7
% flange object immediately after joint 6.
validationFramePath = "/Mirobot/Mirobot_link7";
tipHandle = sim.getObject(validationFramePath);
fprintf("Using CoppeliaSim validation frame: %s\n", validationFramePath);

% Begin from a known stopped state. The validation later starts simulation
% with the unsafe serial bridge disabled, because this scene's dynamic joints
% accept and retain commanded positions only while simulation is running.
if sim.getSimulationState() ~= sim.simulation_stopped
    sim.stopSimulation();
    tStop = tic;
    while sim.getSimulationState() ~= sim.simulation_stopped
        if toc(tStop) > 5
            error("CoppeliaSim did not stop within five seconds.");
        end
        pause(0.05);
    end
end

qInitial = zeros(1,6);
for i = 1:6
    qInitial(i) = sim.getJointPosition(jointHandles(i));
end

% The legacy teaching scene contains a simulation script attached to
% /Mirobot that opens COM8 and mirrors simulated joint angles to a physical
% robot. It also depends on an old global LuaSocket variable. Disable that
% hardware bridge for simulation-only validation. This changes only the
% currently loaded scene unless the user explicitly saves it.
bridgeScript = sim.getScriptAssociatedWithObject(baseHandle);
if bridgeScript >= 0
    bridgeText = sim.getScriptStringParam( ...
        bridgeScript, sim.scriptstringparam_text);
    if contains(string(bridgeText), "sim.serialOpen")
        sim.setObjectInt32Param( ...
            bridgeScript, sim.scriptintparam_enabled, 0);
        fprintf("Disabled the legacy /Mirobot COM-port bridge script " + ...
                "for this simulation session.\n");
    end
end
cleanup = onCleanup(@() restoreValidationState( ...
    sim,jointHandles,qInitial));

sim.startSimulation();
tStart = tic;
while sim.getSimulationState() == sim.simulation_stopped
    if toc(tStart) > 5
        error("CoppeliaSim did not start within five seconds.");
    end
    pause(0.05);
end

% Small configurations make sign, offset and frame errors easy to detect.
qTestsDeg = [ ...
      0,   0,   0,   0,   0,   0; ...
     10,   0,   0,   0,   0,   0; ...
      0,  10,   0,   0,   0,   0; ...
      0,   0,  10,   0,   0,   0; ...
      0,   0,   0,  10,   0,   0; ...
      0,   0,   0,   0,  10,   0; ...
      0,   0,   0,   0,   0,  10; ...
     15, -10,  10,  20, -15,  25; ...
    -20,  15, -20, -15,  10, -30];
qTests = deg2rad(qTestsDeg);

% Joint signs between the selected mDH frame convention and CoppeliaSim.
mdhToSimSign = ones(1,6);
if tableVariant == "drawn_plus90"
    % In the revised drawing Z6 is collinear with, but points opposite to,
    % the positive joint-6 axis stored in the teaching scene.
    mdhToSimSign(6) = -1;
elseif tableVariant == "drawn_physical" || tableVariant == "drawn_physical_v2"
    % Latest drawing follows the positive joint directions of the physical
    % Mirobot/controller. The supplied legacy bridge documents this mapping
    % from physical joint angles to CoppeliaSim joint-object angles.
    mdhToSimSign = [1,-1,-1,1,-1,1];
    if tableVariant == "drawn_physical_v2"
        % The final frame drawing follows the physical Joint-6 positive
        % direction, which direct motion testing showed is opposite to the
        % positive joint-object axis stored in CoppeliaSim.
        mdhToSimSign(6) = -1;
    end
end

% Establish the base transform at the zero configuration before running any
% nonzero tests. The joint-object axes move with upstream joints.
for i = 1:6
    sim.setJointPosition(jointHandles(i),0);
    sim.setJointTargetPosition(jointHandles(i),0);
end
pause(0.01);
qZeroModel = model.thetaOffsets;
TmodelJoint1 = getTransform(robotNoEE,qZeroModel,'link1');
TmodelJoint2 = getTransform(robotNoEE,qZeroModel,'link2');
TC1 = poseToTform(toNumericRow( ...
    sim.getObjectPose(jointHandles(1),baseHandle)));
TC2 = poseToTform(toNumericRow( ...
    sim.getObjectPose(jointHandles(2),baseHandle)));
Bm = makeAxisBasis(TmodelJoint1(1:3,3),TmodelJoint2(1:3,3));
% Express the CoppeliaSim axes with the positive senses chosen by the mDH
% convention before using them to establish the constant base rotation.
Bc = makeAxisBasis(mdhToSimSign(1)*TC1(1:3,3), ...
    mdhToSimSign(2)*TC2(1:3,3));
Rbase = Bc*Bm.';
% The model base origin lies on joint axis 1. Frame 1 is displaced from it
% by d1 along the same axis, so do not align the frame-1 origin to joint 1.
tbase = TC1(1:3,4);
TbaseAlign = [Rbase,tbase; 0 0 0 1];

Tsim = cell(size(qTests,1),1);
Tmat = cell(size(qTests,1),1);
qActualDeg = zeros(size(qTests));
maxJointCommandErrorDeg = zeros(size(qTests,1),1);

for k = 1:size(qTests,1)
    qSim = qTests(k,:).*mdhToSimSign;
    for i = 1:6
        sim.setJointPosition(jointHandles(i), qSim(i));
        sim.setJointTargetPosition(jointHandles(i), qSim(i));
    end

    % Allow the dynamic joint controllers to settle before recording the
    % pose. A fixed short pause is unreliable, especially for Joint 6 and
    % for the larger mixed-configuration transitions.
    tSettle = tic;
    qActualSim = zeros(1,6);
    while true
        for i = 1:6
            qActualSim(i) = sim.getJointPosition(jointHandles(i));
        end
        commandError = atan2(sin(qActualSim-qSim),cos(qActualSim-qSim));
        if max(abs(commandError)) < deg2rad(0.5) || toc(tSettle) > 3
            break
        end
        pause(0.02);
    end
    maxJointCommandErrorDeg(k) = rad2deg(max(abs(commandError)));
    assert(maxJointCommandErrorDeg(k) < 0.5, ...
        "CoppeliaSim did not reach test %d within 3 s; maximum joint " + ...
        "error is %.3f deg.",k,maxJointCommandErrorDeg(k));

    pose = toNumericRow(sim.getObjectPose(tipHandle, baseHandle));
    % CoppeliaSim pose ordering: [x y z qx qy qz qw].
    Tsim{k} = eye(4);
    Tsim{k}(1:3,1:3) = quat2rotm([pose(7), pose(4:6)]);
    Tsim{k}(1:3,4) = pose(1:3).';
    % Use the actual values read back from the scene, rather than assuming
    % that the requested positions were accepted without tracking error.
    qActualDeg(k,:) = rad2deg(qActualSim);
    qPhysical = qActualSim./mdhToSimSign;
    qModel = qPhysical + model.thetaOffsets;
    Tmat{k} = getTransform(robotNoEE, qModel, model.frame6Name);
end

% Confirm that every nominal single-joint test produced substantial motion
% of the intended CoppeliaSim joint. FK is evaluated from the actual readback,
% so dynamic tracking error does not contaminate the geometry comparison.
for i = 1:6
    assert(abs(qActualDeg(i+1,i)) > 5, ...
        "Joint %d did not move sufficiently during its single-joint test.",i);
end

% Calibrate the constant transform from mDH frame 6 to the CoppeliaSim
% Mirobot_link7 reference object at the zero configuration.
Tframe6ToValidation = (TbaseAlign*Tmat{1})\Tsim{1};

fprintf("\nCoppeliaSim versus mDH frame-6 check\n");
disp("Actual CoppeliaSim joint angles [deg]:");
disp(qActualDeg);
fprintf("Test   position error [mm]   orientation error [deg]\n");
positionErrorsMm = zeros(size(qTests,1),1);
orientationErrorsDeg = zeros(size(qTests,1),1);
predictedPositions = zeros(size(qTests,1),3);
simulatedPositions = zeros(size(qTests,1),3);
for k = 1:size(qTests,1)
    Tpred = TbaseAlign*Tmat{k}*Tframe6ToValidation;
    predictedPositions(k,:) = Tpred(1:3,4).';
    simulatedPositions(k,:) = Tsim{k}(1:3,4).';
    positionErrorMm = 1000*norm(Tsim{k}(1:3,4) - Tpred(1:3,4));
    Rerr = Tpred(1:3,1:3).'*Tsim{k}(1:3,1:3);
    orientationErrorDeg = rad2deg(acos(max(-1,min(1,(trace(Rerr)-1)/2))));
    positionErrorsMm(k) = positionErrorMm;
    orientationErrorsDeg(k) = orientationErrorDeg;
    fprintf("%4d   %19.3f   %23.3f\n", ...
        k, positionErrorMm, orientationErrorDeg);
end

fprintf("Maximum errors: %.3f mm, %.3f deg\n", ...
    max(positionErrorsMm),max(orientationErrorsDeg));

evidenceDir = fullfile(fileparts(mfilename('fullpath')),'evidence');
if ~isfolder(evidenceDir)
    mkdir(evidenceDir);
end
validationResults = table((1:size(qTestsDeg,1)).', ...
    qTestsDeg(:,1),qTestsDeg(:,2),qTestsDeg(:,3),qTestsDeg(:,4), ...
    qTestsDeg(:,5),qTestsDeg(:,6), ...
    qActualDeg(:,1)./mdhToSimSign(1), ...
    qActualDeg(:,2)./mdhToSimSign(2), ...
    qActualDeg(:,3)./mdhToSimSign(3), ...
    qActualDeg(:,4)./mdhToSimSign(4), ...
    qActualDeg(:,5)./mdhToSimSign(5), ...
    qActualDeg(:,6)./mdhToSimSign(6), ...
    maxJointCommandErrorDeg,positionErrorsMm,orientationErrorsDeg, ...
    'VariableNames', ...
    {'Test','Requested_q1_deg','Requested_q2_deg','Requested_q3_deg', ...
     'Requested_q4_deg','Requested_q5_deg','Requested_q6_deg', ...
     'Actual_q1_deg','Actual_q2_deg','Actual_q3_deg','Actual_q4_deg', ...
     'Actual_q5_deg','Actual_q6_deg','MaxCommandError_deg', ...
     'PositionError_mm','OrientationError_deg'});
writetable(validationResults,fullfile(evidenceDir,sprintf( ...
    'task1_coppeliasim_validation_%s.csv',model.tableVariant)));

comparisonFigure=figure('Name','Task I CoppeliaSim FK comparison','Color','white');
comparisonLayout=tiledlayout(comparisonFigure,1,2,'TileSpacing','compact', ...
    'Padding','compact');
nexttile(comparisonLayout,1); hold on
plot3(1000*predictedPositions(:,1),1000*predictedPositions(:,2), ...
    1000*predictedPositions(:,3),'bo-','LineWidth',1.5, ...
    'DisplayName','MATLAB mDH prediction');
plot3(1000*simulatedPositions(:,1),1000*simulatedPositions(:,2), ...
    1000*simulatedPositions(:,3),'rx--','LineWidth',1.5, ...
    'DisplayName','CoppeliaSim measurement');
xlabel('X (mm)'); ylabel('Y (mm)'); zlabel('Z (mm)');
title('Frame-6 pose validation'); grid on; axis equal; view(135,25); legend
nexttile(comparisonLayout,2);
yyaxis left
bar(1:numel(positionErrorsMm),positionErrorsMm,0.65);
ylabel('Position error (mm)');
yyaxis right
plot(1:numel(orientationErrorsDeg),orientationErrorsDeg,'o-', ...
    'LineWidth',1.5);
ylabel('Orientation error (deg)'); xlabel('Test configuration');
title('MATLAB–CoppeliaSim error'); grid on
exportgraphics(comparisonLayout,fullfile(evidenceDir,sprintf( ...
    'task1_coppeliasim_fk_comparison_%s.png',model.tableVariant)), ...
    'Resolution',300);

assert(max(positionErrorsMm) < 2, ...
    "Position validation failed: maximum error is at least 2 mm.");
assert(max(orientationErrorsDeg) < 0.1, ...
    "Orientation validation failed: maximum error is at least 0.1 deg.");
disp("Validation passed.");

function row = toNumericRow(value)
if iscell(value)
    row = cell2mat(value);
else
    row = double(value);
end
row = row(:).';
end

function T = poseToTform(pose)
T = eye(4);
T(1:3,1:3) = quat2rotm([pose(7), pose(4:6)]);
T(1:3,4) = pose(1:3).';
end

function B = makeAxisBasis(z1, z2)
e1 = z1/norm(z1);
e2 = z2 - e1*dot(e1,z2);
e2 = e2/norm(e2);
e3 = cross(e1,e2);
B = [e1,e2,e3];
end

function restoreValidationState(sim,jointHandles,qInitial)
try
    if sim.getSimulationState() == sim.simulation_stopped
        sim.startSimulation();
        pause(0.10);
    end
    for i = 1:numel(jointHandles)
        sim.setJointPosition(jointHandles(i),qInitial(i));
        sim.setJointTargetPosition(jointHandles(i),qInitial(i));
    end
    pause(0.01);
    if sim.getSimulationState() ~= sim.simulation_stopped
        sim.stopSimulation();
        tStop = tic;
        while sim.getSimulationState() ~= sim.simulation_stopped
            if toc(tStop) > 5
                break
            end
            pause(0.05);
        end
    end
catch
end
end
