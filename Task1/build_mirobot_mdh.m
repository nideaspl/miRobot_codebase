function [robotNoEE, robotWithEE, model] = build_mirobot_mdh(gripperTcpOffsetMm,mdhProfile)
% Build bare and gripper-equipped Mirobot models from the selected MDH table.

arguments
    gripperTcpOffsetMm (1,1) double = 67
    mdhProfile (1,1) string {mustBeMember(mdhProfile, ...
        ["original","hardware","coppeliasim_aligned"])} = "hardware"
end

model.mdhProfile = mdhProfile;
switch mdhProfile
    case "original"
        % Original drawing convention, retained as a reference for checking later variants.
        model.mdhMmDeg = [ ...
            0.00,     0, 127.00,   0; ...
           29.69,   -90,   0.00, -90; ...
          108.00,     0,   0.00,   0; ...
           20.00,   -90, 168.98,   0; ...
            0.00,    90,   0.00,   0; ...
            0.00,   -90,  24.29,   0];
        model.thetaDefinitions = ["q1";"q2 - 90 deg";"q3"; ...
            "q4";"q5";"q6"];
    case "hardware"
        % Default model for physical joint readings and the real robot's frame convention.
        model.mdhMmDeg = [ ...
            0.00,     0, 127.00,  0; ...
           29.69,    90,   0.00, 90; ...
          108.00,     0,   0.00,  0; ...
           20.00,    90, 168.98,  0; ...
            0.00,   -90,   0.00,-90; ...
            0.00,    90,  24.29,  0];
        model.thetaDefinitions = ["q1";"q2 + 90 deg";"q3"; ...
            "q4";"q5 - 90 deg";"q6"];
    case "coppeliasim_aligned"
        % Scene-aligned joint frames and zero offsets for comparison with CoppeliaSim.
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

model.mdh = [model.mdhMmDeg(:,1)/1000, ...
             deg2rad(model.mdhMmDeg(:,2)), ...
             model.mdhMmDeg(:,3)/1000, ...
             deg2rad(model.mdhMmDeg(:,4))];
model.mdhNoEEMmDeg = model.mdhMmDeg;
model.mdhNoEE = model.mdh;
model.thetaOffsets = model.mdh(:,4).';




model.jointLimitsDeg = [ ...
   -110,  160; ...
    -35,   70; ...
   -120,   60; ...
   -180,  180; ...
   -200,   30; ...
   -360,  360];
model.jointLimits = deg2rad(model.jointLimitsDeg);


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




model.mdhWithEEMmDeg = [model.mdhNoEEMmDeg;0 0 1000*tcpOffsetM 0];
model.mdhWithEE = [model.mdhNoEE;0 0 tcpOffsetM 0];
model.thetaDefinitionsWithEE = [model.thetaDefinitions;"0 (fixed TCP)"];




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

% Build the six revolute joints with the selected MDH geometry.
function robot = makeSixAxisTree(model)
robot = rigidBodyTree("DataFormat", "row", "MaxNumBodies", 7);

for i = 1:6
    body = rigidBody(model.bodyNames{i});
    joint = rigidBodyJoint(model.jointNames{i}, 'revolute');
    setFixedTransform(joint, model.mdh(i,:), 'mdh');


    joint.HomePosition = model.thetaOffsets(i);
    joint.PositionLimits = model.modelJointLimits(i,:);
    body.Joint = joint;



    addLinkCollisionBox(body,model.mdh(i,:));

    if i == 1
        parentName = robot.BaseName;
    else
        parentName = model.bodyNames{i-1};
    end
    addBody(robot, body, parentName);
end
end

% Attach a simple collision box to the link.
function addLinkCollisionBox(body, mdhRow)

A = mdhTransform(mdhRow(1), mdhRow(2), mdhRow(3), mdhRow(4));
R = A(1:3,1:3);
p = A(1:3,4);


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

% Build the rotation that aligns a collision box with a link.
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

% Build a homogeneous transform for one modified-DH row.
function A = mdhTransform(a, alpha, d, theta)
ca = cos(alpha); sa = sin(alpha);
ct = cos(theta); st = sin(theta);
A = [ct,      -st,       0,        a; ...
     st*ca, ct*ca,      -sa,    -d*sa; ...
     st*sa, ct*sa,       ca,     d*ca; ...
        0,     0,         0,         1];
end

