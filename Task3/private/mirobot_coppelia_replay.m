function replay=mirobot_coppelia_replay(api,port,sampleTime)
% Synchronous kinematic playback of a planned Mirobot joint trajectory.
assert(isfolder(api),'Mirobot:API','Remote API folder missing: %s',api);
addpath(api);
% Load the task-local ZeroMQ dependency.
jar=fullfile(api,'jeromq-0.5.2.jar');
assert(isfile(jar),'Mirobot:JeroMQ','Bundled JeroMQ file missing: %s',jar);
if ~any(strcmp(javaclasspath('-all'),jar)),javaaddpath(jar);end
try
    probe=tcpclient('127.0.0.1',port,'Timeout',2);
    clear probe
catch
    error('Mirobot:CoppeliaConnection','CoppeliaSim is not reachable on port %d.',port);
end
client=RemoteAPIClient('host','127.0.0.1','port',port);
sim=client.require('sim');
assert(sim.getSimulationState()==sim.simulation_stopped,'Mirobot:SceneRunning', ...
    'Stop the current CoppeliaSim simulation before starting playback.');
base=sim.getObject('/Mirobot');
tip=sim.getObject('/Mirobot/Mirobot_link7');
joints=zeros(1,6); original=zeros(1,6); originalTarget=zeros(1,6);
for j=1:6
    joints(j)=sim.getObject(sprintf('/Mirobot/joint%d',j));
    original(j)=sim.getJointPosition(joints(j));
    originalTarget(j)=sim.getJointTargetPosition(joints(j));
end
dt=sim.getSimulationTimeStep();
assert(abs(dt-sampleTime)<1e-7,'Mirobot:TimeStep', ...
    'Set the CoppeliaSim simulation time step to %.3f s (currently %.3f s).',sampleTime,dt);

% Detect the scene hardware bridge before starting simulated playback.
script=sim.getScriptAssociatedWithObject(base);
bridgeText='';
hasBridge=false;
if script>=0
    bridgeText=sim.getScriptStringParam(script,sim.scriptstringparam_text);
    hasBridge=~isempty(regexp(bridgeText,'(?i)serialOpen|serialSend|socket|Mirobotconnect','once'));
end
dynamics=sim.getBoolParam(sim.boolparam_dynamics_handling_enabled);
infoTextVisible=sim.getBoolParam(sim.boolparam_infotext_visible);
batch=-1; started=false; stepping=false;
guard=onCleanup(@restoreScene);
if hasBridge
    sim.setScriptStringParam(script,sim.scriptstringparam_text,'-- Serial bridge inactive during playback');
    current=sim.getScriptStringParam(script,sim.scriptstringparam_text);
    assert(~isempty(strfind(current,'Serial bridge inactive')),'Mirobot:SerialBridge', ...
        'Could not deactivate the scene hardware bridge.');
end
sim.setBoolParam(sim.boolparam_dynamics_handling_enabled,false);
sim.setBoolParam(sim.boolparam_infotext_visible,false);
batch=createBatch(sim);
for j=1:6,sim.setJointTargetPosition(joints(j),original(j));end
client.setStepping(true); stepping=true;
sim.startSimulation(); started=true;
step();
replay=struct('sim',sim,'base',base,'tip',tip,'joints',joints, ...
    'initialQ',original,'moveSmooth',@moveSmooth,'apply',@apply,'read',@readPose,'cleanup',guard);

    % Advance the simulator by one step and confirm time advanced.
    function step()
        before=sim.getSimulationTime();
        client.step(true);
        after=sim.getSimulationTime();
        assert(after>before,'Mirobot:SimulationStep','CoppeliaSim simulation did not advance.');
    end

    % Move from the current pose to the start pose with a smooth blend.
    function moveSmooth(target)
        from=readPose();
        distance=max(abs(rad2deg(target-from)));
        if distance<1e-8,return;end
        % Rest-to-rest quintic with peak speed at most 35 deg/s.
        count=max(2,ceil(max(1,1.875*distance/35)/dt));
        for k=1:count
            s=k/count;
            blend=s^3*(10+s*(-15+6*s));
            apply(from+blend*(target-from));
        end
    end

    % Apply a joint sample and advance the simulation clock.
    function apply(target)
        if batch>=0
            sim.callScriptFunction('mirobotReplayPose',batch,num2cell(joints),num2cell(target));
        else
            for j=1:6,sim.setJointPosition(joints(j),target(j));end
        end
        step();
    end

    % Read scene joint angles and the tool pose in the base frame.
    function [q,pose]=readPose()
        if batch>=0
            [q,pose]=sim.callScriptFunction('mirobotReplayRead',batch,num2cell(joints),tip,base);
            q=numericRow(q); pose=numericRow(pose);
        else
            q=zeros(1,6);
            for j=1:6,q(j)=sim.getJointPosition(joints(j));end
            pose=numericRow(sim.getObjectPose(tip,base));
        end
    end

    % Stop playback and restore the scene state after the run.
    function restoreScene()
        if started && sim.getSimulationState()~=sim.simulation_stopped
            sim.stopSimulation();
            for k=1:100
                if sim.getSimulationState()==sim.simulation_stopped,break;end
                if stepping,client.step(true);else,pause(.05);end
            end
        end
        if stepping,client.setStepping(false);end
        sim.setBoolParam(sim.boolparam_infotext_visible,infoTextVisible);
        if batch>=0,sim.removeObjects({batch});end
        if sim.getSimulationState()~=sim.simulation_stopped
            warning('Mirobot:CoppeliaStop','CoppeliaSim did not stop; the hardware bridge was left inactive.');
            return;
        end
        for j=1:6
            sim.setJointPosition(joints(j),original(j));
            sim.setJointTargetPosition(joints(j),originalTarget(j));
        end
        sim.setBoolParam(sim.boolparam_dynamics_handling_enabled,dynamics);
        if hasBridge,sim.setScriptStringParam(script,sim.scriptstringparam_text,bridgeText);end
    end
end

% Install an optional batched joint I/O script in the simulator.
function handle=createBatch(sim)
handle=-1;
try
    code=strjoin([
        "local sim=require('sim')"
        "function mirobotReplayPose(joints, q)"
        "    for i,h in ipairs(joints) do sim.setJointPosition(h,q[i]) end"
        "end"
        "function mirobotReplayRead(joints,tip,base)"
        "    local q={}"
        "    for i,h in ipairs(joints) do q[i]=sim.getJointPosition(h) end"
        "    return q,sim.getObjectPose(tip,base)"
        "end"],newline);
    handle=sim.createScript(sim.scripttype_customization,char(code));
    sim.initScript(handle);
catch
    if handle>=0,sim.removeObjects({handle});end
    handle=-1;
end
end

% Unpack simulator numbers into a row vector.
function row=numericRow(value)
if iscell(value),value=cell2mat(value);end
row=double(value(:)).';
end
