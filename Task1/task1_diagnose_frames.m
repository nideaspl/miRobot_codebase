% Compare each simulator joint origin and axis with the aligned MDH model.
clearvars;
[robotNoEE,~,model] = build_mirobot_mdh(67,"hardware");

apiDir = 'F:/MRes/SURG70001/Example code/Example code/Joint control for CoppeliaSim/Example joint control for CoppeliaSim';
addpath(apiDir);
client = RemoteAPIClient();
sim = client.getObject('sim');
base = sim.getObject('/Mirobot');

if sim.getSimulationState() ~= sim.simulation_stopped
    sim.stopSimulation();
    tStop = tic;
    while sim.getSimulationState() ~= sim.simulation_stopped
        if toc(tStop) > 5
            error('CoppeliaSim did not stop within five seconds.');
        end
        pause(0.05);
    end
end

% Disable the scene's serial bridge before changing joint poses.
bridgeScript = sim.getScriptAssociatedWithObject(base);
if bridgeScript >= 0
    bridgeText = sim.getScriptStringParam( ...
        bridgeScript,sim.scriptstringparam_text);
    if contains(string(bridgeText),'sim.serialOpen')
        sim.setObjectInt32Param( ...
            bridgeScript,sim.scriptintparam_enabled,0);
    end
end

% Save the scene pose and set the joints to zero for comparison.
jointHandles = zeros(1,6);
for i = 1:6
    jointHandles(i) = sim.getObject(sprintf('/Mirobot/joint%d',i));
end
qInitial = zeros(1,6);
for i = 1:6
    qInitial(i) = sim.getJointPosition(jointHandles(i));
end
cleanup = onCleanup(@() restoreJointPositions(sim,jointHandles,qInitial));
for i = 1:6
    sim.setJointPosition(jointHandles(i),0);
end
pause(0.2);

% Read the simulator and model transforms at the same pose.
Tc = cell(1,6);
Tm = cell(1,6);
thetaCandidate = model.thetaOffsets;
for i = 1:6
    Tc{i} = poseToTform(toNumericRow(sim.getObjectPose(jointHandles(i),base)));
    Tm{i} = getTransform(robotNoEE,thetaCandidate,sprintf('link%d',i));
end

% Align the two coordinate frames before comparing origins and axes.
Bm = makeAxisBasis(Tm{1}(1:3,3),Tm{2}(1:3,3));
Bc = makeAxisBasis(Tc{1}(1:3,3),Tc{2}(1:3,3));
Rb = Bc*Bm.';


tb = Tc{1}(1:3,4);

fprintf('i | Coppelia origin mm       | aligned mDH origin mm    | C axis           | aligned mDH axis\n');
for i=1:6
    pc=1000*Tc{i}(1:3,4); pm=1000*(Rb*Tm{i}(1:3,4)+tb);
    zc=Tc{i}(1:3,3); zm=Rb*Tm{i}(1:3,3);
    fprintf('%d | [%8.3f %8.3f %8.3f] | [%8.3f %8.3f %8.3f] | [%6.3f %6.3f %6.3f] | [%6.3f %6.3f %6.3f]\n', ...
        i,pc,pm,zc,zm);
end

% Convert simulator values to a numeric row vector.
function row=toNumericRow(value)
if iscell(value), row=cell2mat(value); else, row=double(value); end
row=row(:).';
end

% Convert a simulator position and quaternion to a transform.
function T=poseToTform(pose)
T=eye(4); T(1:3,1:3)=quat2rotm([pose(7),pose(4:6)]); T(1:3,4)=pose(1:3).';
end

% Build a coordinate basis from two joint-axis directions.
function B=makeAxisBasis(z1,z2)
e1=z1/norm(z1); e2=z2-e1*dot(e1,z2); e2=e2/norm(e2); e3=cross(e1,e2); B=[e1,e2,e3];
end

% Restore the scene joint positions after diagnosis.
function restoreJointPositions(sim,jointHandles,qInitial)
try
    for i=1:numel(jointHandles)
        sim.setJointPosition(jointHandles(i),qInitial(i));
    end
catch
end
end
