function [robotNoEE, robotWithEE, model] = build_mirobot_mdh(gripperTcpOffsetMm,tableVariant)
%BUILD_MIROBOT_MDH Build Group 11 Mirobot models from the proposed mDH table.
%
% [robotNoEE, robotWithEE, model] = build_mirobot_mdh(gripperTcpOffsetMm,tableVariant)
%
% Input
%   gripperTcpOffsetMm  Distance from the joint-6 endpoint/flange frame to
%                       the two-finger gripper TCP, measured along +Z6.
%                       Group 11 measured this distance as 67 mm.
%   tableVariant        "drawn" uses the table in the supplied handwritten
%                       frame diagram. "coppelia_aligned" retains the
%                       previously validated alternative convention.
%
% Outputs
%   robotNoEE    Six-axis model ending at frame 6 (no end-effector).
%   robotWithEE  Same model with a fixed gripper TCP frame.
%   model        Parameters used to build the two models.

arguments
    gripperTcpOffsetMm (1,1) double = 67
    tableVariant (1,1) string {mustBeMember(tableVariant, ...
        ["drawn","drawn_fixed","drawn_plus90","drawn_physical", ...
         "drawn_physical_v2","coppelia_aligned"])} = "drawn_physical_v2"
end

% Proposed modified-DH table. MATLAB expects [a alpha d theta], with
% distances in metres and angles in radians.
switch tableVariant
    case "drawn"
        model.mdhMmDeg = [ ...
            0.00,     0, 127.00,   0; ...
           29.69,   -90,   0.00, -90; ...
          108.00,     0,   0.00,   0; ...
           20.00,   -90, 168.98,   0; ...
            0.00,    90,   0.00,   0; ...
            0.00,   -90,  24.29,   0];
        model.thetaDefinitions = ["q1";"q2 - 90 deg";"q3"; ...
            "q4";"q5";"q6"];
    case "drawn_fixed"
        % Same frame convention as the handwritten table, with the missing
        % joint-5 offset that rotates Z6 onto the physical joint-6 axis.
        model.mdhMmDeg = [ ...
            0.00,     0, 127.00,   0; ...
           29.69,   -90,   0.00, -90; ...
          108.00,     0,   0.00,   0; ...
           20.00,   -90, 168.98,   0; ...
            0.00,    90,   0.00, -90; ...
            0.00,   -90,  24.29,   0];
        model.thetaDefinitions = ["q1";"q2 - 90 deg";"q3"; ...
            "q4";"q5 - 90 deg";"q6"];
    case "drawn_plus90"
        % Exact table from the revised handwritten frame diagram.
        model.mdhMmDeg = [ ...
            0.00,     0, 127.00,   0; ...
           29.69,   -90,   0.00, -90; ...
          108.00,     0,   0.00,   0; ...
           20.00,   -90, 168.98,   0; ...
            0.00,    90,   0.00,  90; ...
            0.00,   -90,  24.29,   0];
        model.thetaDefinitions = ["q1";"q2 - 90 deg";"q3"; ...
            "q4";"q5 + 90 deg";"q6"];
    case "drawn_physical"
        % Exact table from the latest drawing, whose Z2, Z3 and Z5 axes
        % were reversed relative to the Coppelia-oriented drawing.
        model.mdhMmDeg = [ ...
            0.00,     0, 127.00,  0; ...
           29.69,    90,   0.00, 90; ...
          108.00,     0,   0.00,  0; ...
           20.00,    90, 168.98,  0; ...
            0.00,   -90,   0.00, 90; ...
            0.00,    90,  24.29,  0];
        model.thetaDefinitions = ["q1";"q2 + 90 deg";"q3"; ...
            "q4";"q5 + 90 deg";"q6"];
    case "drawn_physical_v2"
        % Final table from the Group 11 physical-direction frame drawing.
        % Relative to the earlier revision, frame 6 is rotated by a constant
        % 180 degrees about Z6; the robot geometry and joint axes are unchanged.
        model.mdhMmDeg = [ ...
            0.00,     0, 127.00,  0; ...
           29.69,    90,   0.00, 90; ...
          108.00,     0,   0.00,  0; ...
           20.00,    90, 168.98,  0; ...
            0.00,   -90,   0.00,-90; ...
            0.00,    90,  24.29,  0];
        model.thetaDefinitions = ["q1";"q2 + 90 deg";"q3"; ...
            "q4";"q5 - 90 deg";"q6"];
    case "coppelia_aligned"
        model.mdhMmDeg = [ ...
            0.00,     0, 127.00,    0; ...
           29.69,   -90,   0.00,  -90; ...
          108.00,     0,   0.00,    0; ...
           20.00,   -90, 168.98,  180; ...
            0.00,   -90,   0.00,  -90; ...
            0.00,    90,  24.29,    0];
        model.thetaDefinitions = ["q1";"q2 - 90 deg";"q3"; ...
            "q4 + 180 deg";"q5 - 90 deg";"q6"];
end
model.tableVariant = tableVariant;

model.mdh = [model.mdhMmDeg(:,1)/1000, ...
             deg2rad(model.mdhMmDeg(:,2)), ...
             model.mdhMmDeg(:,3)/1000, ...
             deg2rad(model.mdhMmDeg(:,4))];
model.mdhNoEEMmDeg = model.mdhMmDeg;
model.mdhNoEE = model.mdh;
model.thetaOffsets = model.mdh(:,4).';

% Manufacturer limits are useful for visualisation and configuration
% checks. Confirm these against the exact teaching robot before commanding
% the real hardware.
model.jointLimitsDeg = [ ...
   -110,  160; ...
    -35,   70; ...
   -120,   60; ...
   -180,  180; ...
   -200,   30; ...
   -360,  360];
model.jointLimits = deg2rad(model.jointLimitsDeg);
% rigidBodyTree configurations contain the complete mDH joint angle
% (physical joint angle plus the fixed table offset).
model.modelJointLimits = model.jointLimits + model.thetaOffsets(:);
model.jointNames = arrayfun(@(i) sprintf('joint%d', i), 1:6, ...
    'UniformOutput', false);
model.bodyNames = arrayfun(@(i) sprintf('link%d', i), 1:6, ...
    'UniformOutput', false);
model.gripperTcpOffsetMm = gripperTcpOffsetMm;

robotNoEE = makeSixAxisTree(model);

robotWithEE = makeSixAxisTree(model);

gripperBody = rigidBody('two_finger_gripper_tcp');
gripperJoint = rigidBodyJoint('gripper_fixed', 'fixed');

if isnan(gripperTcpOffsetMm)
    tcpOffsetM = 0;
    warning('Task1:GripperTCPNotMeasured', ...
        ['The gripper TCP offset has not been measured. The fixed ' ...
         'gripper frame is temporarily coincident with frame 6.']);
else
    mustBeNonnegative(gripperTcpOffsetMm);
    tcpOffsetM = gripperTcpOffsetMm/1000;
end

T6Tcp = eye(4);
T6Tcp(3,4) = tcpOffsetM;
setFixedTransform(gripperJoint, T6Tcp);
gripperBody.Joint = gripperJoint;

% The second mDH model explicitly includes the fixed frame-6-to-TCP row.
% It is a fixed transform, not a seventh actuated joint:
% Rx(0) Tx(0) Rz(0) Tz(Lg), with Lg = 67 mm for Group 11.
model.mdhWithEEMmDeg = [model.mdhNoEEMmDeg;0 0 1000*tcpOffsetM 0];
model.mdhWithEE = [model.mdhNoEE;0 0 tcpOffsetM 0];
model.thetaDefinitionsWithEE = [model.thetaDefinitions;"0 (fixed TCP)"];

% Simplified two-finger-gripper collision geometry. The gripper body frame
% is the TCP, so the palm and fingers extend in the negative Z direction
% back toward frame 6.
gripperLength = max(tcpOffsetM,0.050);
palmLength = min(0.022,0.4*gripperLength);
fingerLength = gripperLength-palmLength;

palm = collisionBox(0.048,0.070,palmLength);
Tpalm = eye(4);
Tpalm(3,4) = -gripperLength+palmLength/2;
addCollision(gripperBody,palm,Tpalm);

finger = collisionBox(0.012,0.012,fingerLength);
for fingerSide = [-1,1]
    Tfinger = eye(4);
    Tfinger(2,4) = fingerSide*0.025;
    Tfinger(3,4) = -fingerLength/2;
    addCollision(gripperBody,finger,Tfinger);
end

addBody(robotWithEE, gripperBody, 'link6');

model.frame6Name = 'link6';
model.tcpName = 'two_finger_gripper_tcp';
end

function robot = makeSixAxisTree(model)
robot = rigidBodyTree("DataFormat", "row", "MaxNumBodies", 7);

for i = 1:6
    body = rigidBody(model.bodyNames{i});
    joint = rigidBodyJoint(model.jointNames{i}, 'revolute');
    setFixedTransform(joint, model.mdh(i,:), 'mdh');
    % MATLAB ignores theta in an mDH row for a revolute joint. Store the
    % constant table offset as the joint home position instead.
    joint.HomePosition = model.thetaOffsets(i);
    joint.PositionLimits = model.modelJointLimits(i,:);
    body.Joint = joint;

    % Add the collision geometry before inserting the body into the tree.
    % addBody copies the body, so later collision edits are not retained.
    addLinkCollisionBox(body,model.mdh(i,:));

    if i == 1
        parentName = robot.BaseName;
    else
        parentName = model.bodyNames{i-1};
    end
    addBody(robot, body, parentName);
end
end

function addLinkCollisionBox(body, mdhRow)
% Translation and rotation of the child frame at q_i = 0.
A = mdhTransform(mdhRow(1), mdhRow(2), mdhRow(3), mdhRow(4));
R = A(1:3,1:3);
p = A(1:3,4);

% Parent origin expressed in the child frame.
v = -R.'*p;
L = norm(v);
thickness = 0.035;

if L < 1e-6
    box = collisionBox(thickness, thickness, thickness);
    addCollision(body, box, eye(4));
    return
end

box = collisionBox(thickness, thickness, L);
T = eye(4);
T(1:3,1:3) = alignLocalZ(v);
T(1:3,4) = v/2;
addCollision(body, box, T);
end

function R = alignLocalZ(v)
zAxis = v/norm(v);
reference = [0; 0; 1];
if abs(dot(zAxis, reference)) > 0.95
    reference = [0; 1; 0];
end
xAxis = cross(reference, zAxis);
xAxis = xAxis/norm(xAxis);
yAxis = cross(zAxis, xAxis);
R = [xAxis, yAxis, zAxis];
end

function A = mdhTransform(a, alpha, d, theta)
ca = cos(alpha); sa = sin(alpha);
ct = cos(theta); st = sin(theta);
A = [ct,      -st,       0,        a; ...
     st*ca, ct*ca,      -sa,    -d*sa; ...
     st*sa, ct*sa,       ca,     d*ca; ...
        0,     0,         0,         1];
end
