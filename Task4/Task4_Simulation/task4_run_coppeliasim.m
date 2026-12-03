function task4_run_coppeliasim(apiPort)
% Replay the Task 4 pick-and-place plan in CoppeliaSim and log the result.

arguments
    apiPort (1,1) double {mustBeInteger,mustBeInRange(apiPort,1,65535)} = 23000
end

clc; close all
fprintf('CoppeliaSim sequence started.\n');
folder = fileparts(mfilename('fullpath'));
c.folder = folder;
c.scene = fullfile(folder,'Task4_Group11_Gripper.ttt');
c.out = fullfile(folder,'results');
if ~isfolder(c.out), mkdir(c.out); end
c.host = '127.0.0.1';
c.port = apiPort;
c.dt = 0.05;


c.pick = [0 300 10; 0 -300 10] / 1000;
c.place = [250 -40 50; 250 20 80] / 1000;
c.openGap = 34 / 1000;
c.closedGap = 20 / 1000;
c.tilt = deg2rad(30);
c.handTime = 0.8;


c.jointSpeed = deg2rad([20 20 25 35 35 40]);
c.jointAcceleration = deg2rad([40 40 50 70 70 80]);
c.cartSpeed = 0.040;
c.cartAcceleration = 0.12;
c.timeReserve = 1.10;
c.minStageTime = 1;

% Connect to CoppeliaSim, load the robot scene, and build the motion plan.
[client,sim] = connect_sim(c);
cleanup = onCleanup(@() disconnect_sim(client,sim));
[model,bridge] = load_robot(sim,c);
plan = make_plan(model,c);
sim.setBoolParam(sim.boolparam_infotext_visible,false);


n = size(plan.q,1);
log.q = zeros(n,6);
log.time = zeros(n,1);
log.tip = zeros(n,3);
log.cubeXYZ = zeros(n,3,2);
log.phase = plan.phase;
log.source = 'CoppeliaSim';
sim.setStepping(true);
sim.startSimulation();
% Apply each joint and gripper sample and record the scene response.
for k = 1:n
    event = plan.event(k);
    sim.callScriptFunction('command',bridge,plan.q(k,:),plan.gap(k),event);
    if k > 1, sim.step(); end
    state = sim.callScriptFunction('state',bridge);
    log.q(k,:) = numbers(state.q);
    log.time(k) = state.time;
    T = matrix4(state.tip);
    log.tip(k,:) = T(1:3,4).';
    for gift = 1:2
        T = matrix4(state.cube{gift});
        log.cubeXYZ(k,:,gift) = T(1:3,4).';
    end
    if event > 0
        fprintf('Gift %d picked.\n',event);
    elseif event < 0
        fprintf('Gift %d placed.\n',-event);
    end
end
% Finish playback and save the logged trajectory.
sim.pauseSimulation();


log.qd = zeros(size(log.q));
for j = 1:6, log.qd(:,j) = gradient(log.q(:,j),log.time); end
stamp = char(datetime('now','Format','yyyyMMdd_HHmmss'));
save(fullfile(c.out,['task4_simulation_' stamp '.mat']),'log','plan');
plot_results(log,plan.event,c);
fprintf('TASK4_COMPLETE: returned to home (%.2f s).\n',log.time(end));
end

% Read the scene joint chain and prepare a bridge for joint and gripper commands.
function [m,bridge] = load_robot(sim,c)

if sim.getSimulationState() ~= sim.simulation_stopped
    sim.stopSimulation();
    while sim.getSimulationState() ~= sim.simulation_stopped, pause(0.05); end
end
current = char(sim.getStringParam(sim.stringparam_scene_path_and_name));
if strcmp(current,c.scene)
    sim.loadScene(c.scene);
else
    sim.loadScene([c.scene '@keepCurrent']);
end
sim.setFloatParam(sim.floatparam_simulation_time_step,c.dt);
J = zeros(4,4,6);
limits = zeros(6,2);
for j = 1:6
    handle = sim.getObject(sprintf('/Mirobot/joint%d',j));
    sim.setJointPosition(handle,0);
    J(:,:,j) = matrix4(sim.getObjectMatrix(handle,sim.handle_world));
    [cyclic,interval] = sim.getJointInterval(handle);
    interval = numbers(interval);
    limits(j,:) = [interval(1) sum(interval)];
    if cyclic, limits(j,:) = [-pi pi]; end
end
tip = sim.getObject('/Mirobot/Task4TCP');
m.F(:,:,1) = J(:,:,1);
for j = 2:6, m.F(:,:,j) = J(:,:,j-1) \ J(:,:,j); end
m.E = J(:,:,6) \ matrix4(sim.getObjectMatrix(tip,sim.handle_world));
m.limits = limits;


old = sim.getObject('/Task4Bridge');
sim.removeObjects({old});
bridge = sim.createScript(sim.scripttype_customization,bridge_text(),0,'lua');
sim.setObjectAlias(bridge,'Task4Bridge');
end

% Build the Lua bridge used to apply commands and read scene feedback.
function code = bridge_text()

code = strjoin([
    "sim=require('sim')"
    "local joints,tip,root,left,right,cubes"
    "function sysCall_init()"
    "    joints={}; for i=1,6 do joints[i]=sim.getObject('/Mirobot/joint'..i) end"
    "    tip=sim.getObject('/Mirobot/Task4TCP')"
    "    root=sim.getObject('/Mirobot/Task4Gripper')"
    "    left=sim.getObject('/Mirobot/Task4FingerL')"
    "    right=sim.getObject('/Mirobot/Task4FingerR')"
    "    cubes={sim.getObject('/Cube1'),sim.getObject('/Cube2')}"
    "end"
    "function command(q,gap,event)"
    "    for i=1,6 do sim.setJointPosition(joints[i],q[i]) end"
    "    sim.setObjectPosition(left,{-(gap/2+0.002),0,-0.0475},root)"
    "    sim.setObjectPosition(right,{gap/2+0.002,0,-0.0475},root)"
    "    if event>0 then sim.setObjectParent(cubes[event],tip,true)"
    "    elseif event<0 then sim.setObjectParent(cubes[-event],sim.handle_world,true) end"
    "end"
    "function state()"
    "    local q={}; for i=1,6 do q[i]=sim.getJointPosition(joints[i]) end"
    "    local cube={}; for i=1,2 do cube[i]=sim.getObjectMatrix(cubes[i],sim.handle_world) end"
    "    return {q=q,tip=sim.getObjectMatrix(tip,sim.handle_world),cube=cube,time=sim.getSimulationTime()}"
    "end"
],newline);
code = char(code);
end

% Export simulated joint histories and the tool path.
function plot_results(log,events,c)
eventIndices = find(events ~= 0);
indices = [1;eventIndices;numel(log.time)];
names = ["Home","Pick 1","Place 1","Pick 2","Place 2","Home"];
home = [true;false(size(eventIndices));true];
pick = [false;events(eventIndices)>0;false];
place = [false;events(eventIndices)<0;false];
groups = [home pick place];
[~,colorIndex] = max(groups,[],2);
eventColors = [0.35 0.35 0.35;0 0.48 0.23;0.78 0.12 0.15];
eventNames = ["Home","Pick","Place"];
eventStyles = [":","--","-."];
jointColors = lines(6);
guideColor = [0.48 0.50 0.54];
eventTimes = log.time(indices);
timeLimits = [0 ceil(log.time(end)/10)*10+2];
data = {log.q,log.qd};
figureNames = ["Task IV simulated positions","Task IV simulated velocities"];
axisNames = ["Joint angle (deg)","Joint velocity (deg/s)"];
titles = ["Angular Positions of All Six Robot Joints over Time", ...
          "Angular Velocities of All Six Robot Joints over Time"];
files = ["joint_positions.png","joint_speeds.png"];
for j = 1:2
    f = figure('Color','w','Name',figureNames(j),'Position',[120 80 1160 850]);
    layout = tiledlayout(f,10,2,'TileSpacing','compact','Padding','compact');
    timeAxes = gobjects(8,1);
    for joint = 1:6
        ax = nexttile(layout,[3 1]);
        timeAxes(joint) = ax;
        plot(ax,log.time,rad2deg(data{j}(:,joint)), ...
            'Color',jointColors(joint,:),'LineWidth',1.3);
        grid(ax,'on'); box(ax,'on');
        ax.FontSize = 11;
        title(ax,sprintf('J%d',joint),'FontSize',13);
        xlim(ax,timeLimits);
        if joint <= 4
            xticklabels(ax,[]);
        end
        for event = 1:numel(indices)
            xline(ax,eventTimes(event), ...
                'LineStyle',eventStyles(colorIndex(event)),'Color',guideColor);
        end
    end
    for column = 1:2
        band = nexttile(layout,18+column);
        timeAxes(6+column) = band;
        draw_event_timeline(band,eventTimes,names,timeLimits);
    end
    linkaxes(timeAxes,'x');
    title(layout,titles(j),'FontSize',15);
    xlabel(layout,'Time (s)','FontSize',13);
    ylabel(layout,axisNames(j),'FontSize',13);
    exportgraphics(f,fullfile(c.out,files(j)),'Resolution',300);
end

f = figure('Color','w','Name','Task IV simulated tip','Position',[180 80 960 650]);
ax = axes(f); hold(ax,'on'); ax.SortMethod = 'childorder';
p = 1000*log.tip;
plot3(ax,p(:,1),p(:,2),p(:,3),'b-','LineWidth',2,'DisplayName','Tip trajectory');
points = p(indices(1:end-1),:);
for group = 1:3
    marker = points(groups(1:end-1,group),:);
    scatter3(ax,marker(:,1),marker(:,2),marker(:,3),45,eventColors(group,:), ...
        'filled','DisplayName',eventNames(group));
end
labelOffsetsY = [-25 40 32 -36 -29];
labelOffsetsZ = [8 -5 12 7 12];
for j = 1:size(points,1)
    text(ax,points(j,1),points(j,2)+labelOffsetsY(j),points(j,3)+labelOffsetsZ(j),names(j), ...
        'Color',eventColors(colorIndex(j),:), ...
        'FontWeight','bold','HorizontalAlignment','center', ...
        'VerticalAlignment','bottom');
end
xlabel(ax,'X (mm)'); ylabel(ax,'Y (mm)'); zlabel(ax,'Height Z (mm)');
title(ax,'Three-Dimensional Path Traced by the Robot Tip');
grid(ax,'on'); box(ax,'on');
xlim(ax,[-70 320]); ylim(ax,[-350 350]); zlim(ax,[0 250]);
daspect(ax,[1 1 1]); view(ax,[50 21]); camup(ax,[0 0 1]); camproj(ax,'orthographic');
legend(ax,'Location','northeast');
exportgraphics(f,fullfile(c.out,'tip_trajectory.png'),'Resolution',300);
end

% Mark grasp, release, and transfer events on the time axis.
function draw_event_timeline(ax,eventTimes,names,timeLimits)
phases = ["Move 1","Carry 1","Move 2","Carry 2","Return"];
phaseColors = [0.87 0.84 0.95;0.77 0.86 0.95;0.87 0.84 0.95; ...
               0.77 0.86 0.95;0.88 0.90 0.93];
hold(ax,'on'); axis(ax,'off');
xlim(ax,timeLimits); ylim(ax,[-0.78 0.68]);
for k = 1:numel(phases)
    startTime = eventTimes(k);
    endTime = eventTimes(k+1);
    patch(ax,[startTime endTime endTime startTime],[0 0 0.52 0.52], ...
        phaseColors(k,:),'EdgeColor','white');
    text(ax,(startTime+endTime)/2,0.26,phases(k), ...
        'HorizontalAlignment','center','FontSize',10,'Color',[0.18 0.23 0.32]);
end
alignment = ["left","left","center","center","right","right"];
for k = 1:numel(eventTimes)
    time = eventTimes(k);
    line(ax,[time time],[-0.12 0], 'Color',[0.42 0.47 0.55]);
    text(ax,time,-0.18,names(k),'HorizontalAlignment',alignment(k), ...
        'VerticalAlignment','top','FontSize',10,'FontWeight','bold');
end
end

% Convert a CoppeliaSim transformation matrix to homogeneous form.
function T = matrix4(v)
T = [reshape(numbers(v),4,3).'; 0 0 0 1];
end

% Unpack numeric values returned by the simulator.
function v = numbers(v)
if iscell(v), v = cell2mat(v); end
v = v(:).';
end


% Assemble both pick-and-place sequences into one sampled trajectory.
function plan=make_plan(m,c)

Q=zeros(0,6);Gap=zeros(0,1);Event=zeros(0,1);Phase=strings(0,1);
Segments=struct('name',{},'first',{},'last',{});
q=zeros(1,6);gap=c.openGap;
for gift=1:2
    s=3-2*gift;a=s*c.tilt;R=[1 0 0;0 cos(a) -sin(a);0 sin(a) cos(a)];
    pre=[0 s*.3 .055];seed=[s*1.5 .8 0 0 -.8 -s*1.5];
    target=solve_ik(m,pre,R,seed);joint(target,name('approach'));
    cart(c.pick(gift,:),R,name('descend'));hand(c.closedGap,name('close'),gift);
    P=[0 s*.3 .055;0 s*.22 .08;0 s*.22 .17;.16 s*.18 .17;.25 s*.08 .17];
    names=["lift","retract","raise","transfer1","transfer2"];
    for k=1:size(P,1),cart(P(k,:),R,name(names(k)));end
    if gift==1,outY=-.085;else,outY=.065;end
    place=c.place(gift,:);out=[place(1) outY .17];hover=place+[0 0 .002];
    cart(out,R,name('outside'));
    cart([out(1:2) hover(3)],R,name('lower_outside'));
    cart(hover,R,name('insert'));cart(place,R,name('place'));
    hand(c.closedGap,name('release'),-gift);hand(c.openGap,name('open'),0);
    cart(hover,R,name('clear'));cart([out(1:2) hover(3)],R,name('withdraw'));
    cart(out,R,name('retreat'));
end
joint(zeros(1,6),'return_zero');
qd=zeros(size(Q));qdd=qd;
for i=1:6,qd(:,i)=gradient(Q(:,i),c.dt);qdd(:,i)=gradient(qd(:,i),c.dt);end
plan=struct('q',Q,'gap',Gap,'event',Event,'phase',Phase,'segments',Segments,...
    'time',(0:size(Q,1)-1)'*c.dt,'qd',qd,'qdd',qdd,'model',m,'config',c);
plan.tip=zeros(size(Q,1),3);
for k=1:size(Q,1),T=forward_kinematics(m,Q(k,:));plan.tip(k,:)=T(1:3,4).';end
save(fullfile(c.out,'make_plan.mat'),'plan');
    % Prefix the stage label with the gift number.
    function x=name(suffix),x=sprintf('gift%d_%s',gift,suffix);end
    % Apply a quintic blend with zero endpoint speed and acceleration.
    function b=blend(u),b=10*u.^3-15*u.^4+6*u.^5;end
    % Append a sampled stage and record its label and event.
    function append(qs,gs,label,event)
        first=size(Q,1)+1;ev=zeros(size(qs,1),1);ev(end)=event;
        if ~isempty(Q),qs(1,:)=[];gs(1)=[];ev(1)=[];end
        Q=[Q;qs];Gap=[Gap;gs(:)];Event=[Event;ev];
        Phase=[Phase;repmat(string(label),size(qs,1),1)];
        Segments(end+1)=struct('name',label,'first',first,'last',size(Q,1));
        q=qs(end,:);gap=gs(end);
    end
    % Interpolate a joint-space transfer.
    function joint(target,label)
        delta=target-q;
        duration=max([1.2,1.875*abs(delta)./c.jointSpeed,...
            sqrt(5.773502692*abs(delta)./c.jointAcceleration)])*c.timeReserve;
        n=ceil(duration/c.dt);u=(0:n)'/n;
        append(q+blend(u)*delta,repmat(gap,n+1,1),label,0);
    end
    % Solve IK along a timed Cartesian segment.
    function cart(p,R,label)
        Ta=forward_kinematics(m,q);pa=Ta(1:3,4).';dist=norm(p-pa);
        duration=max([c.minStageTime,1.875*dist/c.cartSpeed,...
            sqrt(5.773502692*dist/c.cartAcceleration)])*c.timeReserve;
        for attempt=1:5
            n=ceil(duration/c.dt);qs=zeros(n+1,6);qs(1,:)=q;seed=q;
            for j=1:n
                u=blend(j/n);seed=solve_ik(m,(1-u)*pa+u*p,R,seed);qs(j+1,:)=seed;
            end
            v=zeros(size(qs));acc=v;
            for j=1:6,v(:,j)=gradient(qs(:,j),c.dt);acc(:,j)=gradient(v(:,j),c.dt);end
            factor=max([max(abs(v)./c.jointSpeed,[],'all'),sqrt(max(abs(acc)./c.jointAcceleration,[],'all'))]);
            if factor<=.98,break;end
            duration=duration*max(1.05,factor*c.timeReserve);
        end
        append(qs,repmat(gap,n+1,1),label,0);
    end
    % Interpolate the gripper opening at a fixed arm pose.
    function hand(target,label,event)
        n=ceil(c.handTime/c.dt);u=(0:n)'/n;
        append(repmat(q,n+1,1),gap+(target-gap)*blend(u),label,event);
    end
end


% Iterate bounded inverse kinematics for a target pose.
function q=solve_ik(m,p,R,seed)

q=seed(:);lo=m.limits(:,1);hi=m.limits(:,2);q=max(lo,min(hi,q));
y=[p(:);.08*R(:)];best=Inf;
for k=1:160
    [T,J]=forward_kinematics(m,q);e=y-[T(1:3,4);.08*reshape(T(1:3,1:3),9,1)];
    if norm(e)<1e-10,q=q.';return;end
    [U,S,V]=svd(J,'econ');s=diag(S);d=V*((s./(s.^2+1e-14)).*(U.'*e));
    d=d*min(1,.20/max(1e-12,max(abs(d))));accepted=false;
    for a=0:13
        trial=max(lo,min(hi,q+d*2^(-a)));Tt=forward_kinematics(m,trial);
        et=y-[Tt(1:3,4);.08*reshape(Tt(1:3,1:3),9,1)];
        if norm(et)<norm(e),q=trial;accepted=true;best=norm(et);break;end
    end
    if ~accepted,break;end
end
error('Task4:IK','IK did not converge at [%.1f %.1f %.1f] mm; residual %.3g.',p*1000,best);
end


% Evaluate scene-based forward kinematics and its analytical Jacobian.
function [T,J]=forward_kinematics(m,q)


T=eye(4);Z=zeros(3,6);O=Z;
for i=1:6
    T=T*m.F(:,:,i);Z(:,i)=T(1:3,3);O(:,i)=T(1:3,4);
    c=cos(q(i));s=sin(q(i));T=T*[c -s 0 0;s c 0 0;0 0 1 0;0 0 0 1];
end
T=T*m.E;
if nargout>1
    R=T(1:3,1:3);J=zeros(12,6);
    for i=1:6
        z=Z(:,i);S=[0 -z(3) z(2);z(3) 0 -z(1);-z(2) z(1) 0];
        J(:,i)=[cross(z,T(1:3,4)-O(:,i));.08*reshape(S*R,9,1)];
    end
end
end


% Open the ZeroMQ connection and expose simulator commands.
function [client,sim] = connect_sim(c)

jar = fullfile(c.folder,'jeromq-0.5.2.jar');
if ~any(contains(string(javaclasspath('-all')),'jeromq-0.5.2.jar'))
    javaaddpath(jar);
end
client.context = org.zeromq.ZContext();
client.socket = client.context.createSocket(org.zeromq.SocketType.REQ);
client.socket.setReceiveTimeOut(10000);
client.socket.setSendTimeOut(10000);
client.socket.setLinger(0);
client.socket.connect(java.lang.String(sprintf('tcp://%s:%d',c.host,c.port)));
client.uuid = char(java.util.UUID.randomUUID);
try
    remote_call(client,'zmqRemoteApi.require',{'sim'});
    info = remote_call(client,'zmqRemoteApi.info',{'sim'});
    fields = fieldnames(info);
    sim = struct();
    for k = 1:numel(fields)
        name = fields{k};
        if isfield(info.(name),'const')
            sim.(name) = info.(name).const;
        elseif isfield(info.(name),'func')
            sim.(name) = @(varargin) remote_call(client,['sim.' name],varargin);
        end
    end
catch ME
    client.socket.close(); client.context.close();
    rethrow(ME)
end
end

% Send one remote API request and handle callback replies.
function varargout = remote_call(client,fn,args)
request = struct('func',fn,'args',{args},'uuid',client.uuid,...
    'ver',2,'lang','matlab','argsL',numel(args));
response = exchange(client,request);
while isfield(response,'func')
    if strcmp(response.func,'_*repeat*_')
        response = exchange(client,request);
    else
        reply = struct('func','_*executed*_','args',{{}},'uuid',client.uuid,...
            'ver',2,'lang','matlab','argsL',0);
        response = exchange(client,reply);
    end
end
if isfield(response,'err'), error('Task4:Remote','%s',response.err); end
if isempty(response.ret)
    varargout = {};
else
    varargout = response.ret;
end
end

% Exchange one CBOR message over ZeroMQ.
function response = exchange(client,request)
message = org.zeromq.ZMsg();
message.add(org.zeromq.ZFrame(cbor_encode(request)));
message.send(client.socket,0);
message = org.zeromq.ZMsg.recvMsg(client.socket,0);
if isempty(message)
    error('Task4:Connection','No reply. Open CoppeliaSim and run this file again.');
end
frame = message.pop();
response = cbor_decode(typecast(frame.getData(),'uint8'));
end

% Stop stepping and release the simulation connection.
function disconnect_sim(client,sim)
try
    if sim.getSimulationState() ~= sim.simulation_stopped, sim.pauseSimulation(); end
    sim.setStepping(false);
    remote_call(client,'_*end*_',{});
catch
end
client.socket.close();
client.context.close();
end


% Decode one CBOR value and return the remaining bytes.
function [o,d1] = cbor_decode(d)
    major = bitshift(bitand(d(1), 0xE0), -5);
    info = bitand(d(1), 0x1F);
    d1 = d(2:end);
    d1 = d1(:)';
    as = @(x,t) typecast(flip(x), t);
    if major ~= 7
        if info < 24
            info1 = double(info);
        elseif info == 24
            info1 = double(d1(1));
            d1 = d1(2:end);
        elseif info == 25
            info1 = double(as(d1(1:2), 'uint16'));
            d1 = d1(3:end);
        elseif info == 26
            info1 = double(as(d1(1:4), 'uint32'));
            d1 = d1(5:end);
        elseif info == 27
            info1 = double(as(d1(1:8), 'uint64'));
            d1 = d1(9:end);
        elseif info == 31
            info1 = NaN;
        elseif info > 27
            error('malformed data (info > 27)');
        end
    end
    if major == 0
        if isnan(info1) error('malformed data (int + undefined length)'); end
        o = info1;
    elseif major == 1
        if isnan(info1) error('malformed data (negative int + undefined length)'); end
        o = -1 - info1;
    elseif major == 2
        if isnan(info1) error('undefined length byte strings are not supported by this decoder'); end
        o = d1(1:info1);
        d1 = d1((info1+1):end);
    elseif major == 3
        if isnan(info1) error('undefined length text strings are not supported by this decoder'); end
        o = native2unicode(d1(1:info1), 'UTF-8');
        d1 = d1((info1+1):end);
    elseif major == 4
        if isnan(info1) info1 = 1e10; end
        o = {};
        for i=1:info1
            if d1(1) == 255 d1 = d1(2:end); break; end
            [o{i}, d1] = cbor_decode(d1);
        end
    elseif major == 5
        if isnan(info1) info1 = 1e10; end
        n = {};
        v = {};
        for i=1:info1
            if d1(1) == 255 d1 = d1(2:end); break; end
            [n{i}, d1] = cbor_decode(d1);
            [v{i}, d1] = cbor_decode(d1);
            if n{i}(1) == '_'

                n{i} = sprintf('x%s', n{i});
            end
        end
        o = cell2struct(v, n, 2);
    elseif major == 7
        if info == 24

            info = d1(1);
            d1 = d1(2:end);
            if info < 32 error('malformed simple value (0..31 in byte ext)'); end
        end

        if info == 20
            o = false;
        elseif info == 21
            o = true;
        elseif info == 22
            o = NaN;
        elseif info == 23
            error('cannot decode undefined value');
        elseif info == 25
            f16 = as(d1(1:2), 'uint16');
            d1 = d1(3:end);


            sign = (-1) ^ double(bitget(f16,16));
            expo = bitshift(bitand(f16,0x7C00),-10);
            frac = bitand(f16,0x03FF);
            if expo == 0
                o = sign * 2^-14 * double(frac) / 1024;
            elseif expo == 0x1F && frac == 0
                o = sign * inf;
            elseif expo == 0x1F && frac ~= 0
                o = nan;
            else
                o = sign * 2^(double(expo) - 15) * (1 + double(frac) / 1024);
            end
        elseif info == 26
            o = as(d1(1:4), 'single');
            d1 = d1(5:end);
        elseif info == 27
            o = as(d1(1:8), 'double');
            d1 = d1(9:end);
        elseif info == 31

            error('unexpected break');
        else
            error('unrecognized simple value: %d', info);
        end
    end
end


% Encode a MATLAB value as CBOR for the remote API.
function [d] = cbor_encode(o)
    HDR = @(major, info) cbor_encode({'@HDR', {}; major, info});
    tobytes = @(x) flip(typecast(x, 'uint8'));


    if isa(o, 'cell') && isequal(size(o), [2, 2]) && strcmp(o{1,1}, '@HDR')
        major = o{2,1};
        info = o{2,2};
        if info < 0
            error('info value cannot be negative');
        elseif info < 24 || major == 7
            d = [uint8(info)];
        elseif info < 2^8
            d = [24, uint8(info)];
        elseif info < 2^16
            d = [25, tobytes(uint16(info))];
        elseif info < 2^32
            d = [26, tobytes(uint32(info))];
        elseif info < 2^64
            d = [27, tobytes(uint64(info))];
        else
            error('info value too big: %d', info);
        end
        d(1) = uint8( ...
            bitor( ...
                bitshift(uint8(major), 5), ...
                bitand(0x1F, uint8(d(1))) ...
            ) ...
        );
        return
    end


    if isnumeric(o) && numel(o) == 1 && isnan(o)
        d = [HDR(7, 22)];
        return
    end


    l = numel(o);
    if l == 0
        d = [HDR(4, 0)];
        return
    elseif (iscell(o) || l > 1) && isvector(o)
        if isa(o, 'char')

        elseif isa(o, 'uint8')

            d = [HDR(2, l), o(:)'];
            return
        elseif iscell(o)

            d = [HDR(4, l)];
            for i=1:l; d = [d, cbor_encode(o{i})]; end
            return
        else

            d = [HDR(4, l)];
            for i=1:l; d = [d, cbor_encode(o(i))]; end
            return
        end
    elseif l > 1
        error('cannot encode nd-matrix');
    end


    if isa(o, 'struct')

        n = fieldnames(o);
        info = struct2cell(o);
        l = numel(n);
        d = [HDR(5, l)];
        for i=1:l; d = [d, cbor_encode(n{i}), cbor_encode(info{i})]; end
    elseif isa(o, 'single')
        if mod(o, 1) == 0; d = cbor_encode(int64(o)); return; end
        d = [HDR(7, 26), tobytes(o)];
    elseif isa(o, 'double')
        if mod(o, 1) == 0; d = cbor_encode(int64(o)); return; end
        d = [HDR(7, 27), tobytes(o)];
    elseif isa(o, 'integer')
        if o < 0
            d = [HDR(1, -1 - o)];
        else
            d = [HDR(0, o)];
        end
    elseif isa(o, 'char')
        u = unicode2native(o, 'UTF-8');
        l = numel(u);
        d = [HDR(3, l), u];
    elseif isa(o, 'string')
        d = cbor_encode(char(o));
    elseif isa(o, 'logical')
        if o
            d = [HDR(7, 21)];
        else
            d = [HDR(7, 20)];
        end
    else
        error('unsupported type: %s', class(o));
    end
end

