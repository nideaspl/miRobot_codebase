function results=bonus_run_simulation(setup,playback)
% Generate, run, and validate the drawing trajectory in CoppeliaSim.

arguments
    setup (1,1) string {mustBeMember(setup,["upright","hardware"])} = "hardware"
    playback (1,1) string {mustBeMember(playback,["auto","preview","dynamic"])} = "auto"
end
% Choose the playback mode for the selected board setup.
if playback=="auto"
    if setup=="upright"
        playback="preview";
    else
        playback="dynamic";
    end
end
preview=playback=="preview";
drawingPipeline = bonus_drawing_pipeline();
clc; close all; fprintf('Bonus Task VI: CoppeliaSim drawing started.\n');
root=fileparts(mfilename('fullpath'));
evidence=fullfile(root,'result');
sceneStem='Bonus_painting';
overrides=struct();
if setup=="upright"


    overrides=struct('penDropMm',148,'boardLowEdgeXMm',155,'boardTiltDeg',15, ...
        'boardLateralRiseMm',0,'planarJ5Deg',25, ...
        'rowVMm',0,'letterHeightMm',70.5,'penNormal',false,'maxPenTiltDeg',10);
    evidence=fullfile(evidence,'upright');
    sceneStem='Bonus_painting_centered';
end
if preview && setup=="hardware"
    evidence=fullfile(evidence,'hardware_preview');
    sceneStem='Bonus_painting_hardware_preview';
end
if ~isfolder(evidence),mkdir(evidence);end
addpath(fullfile(fileparts(root),'Task1'));

% Generate board strokes, then build the matching robot model.
[cfg,plan]=drawingPipeline.generate_paths(overrides);
fprintf('Pen tip extension: %.0f mm; full pen model: %.0f mm.\n', ...
    cfg.penDropMm,cfg.penDropMm+cfg.penTailMm);
[robot,model]=drawingPipeline.build_robot(cfg);
simSign=[1 -1 -1 1 -1 -1];


fprintf('Planning the joint trajectory (pen within %.0f deg of the paper normal):\n', ...
    cfg.maxPenTiltDeg);
if cfg.penNormal
    trajectory=drawingPipeline.plan_normal(robot,model,plan,cfg);
else
    trajectory=drawingPipeline.plan_planar(robot,model,plan,cfg);
end
qModel=trajectory.q; tipCommand=trajectory.tip;
penDown=trajectory.penDown; figureId=trajectory.figureId;
qPhysical=qModel-model.thetaOffsets;
% Check joint continuity and clearances before opening the simulator connection.
jointStep=rad2deg(max(abs(diff(qPhysical)),[],1));
fprintf('Largest joint change between samples: %s deg.\n',mat2str(jointStep,2));
assert(max(jointStep(:))<10,'Bonus:BranchJump', ...
    'The IK solution jumps %.1f deg between neighbouring samples.',max(jointStep(:)));
clearance=armClearance(robot,model,qModel,cfg);
fprintf('Smallest arm-to-board clearance (joint frames): %.1f mm.\n',clearance);
toolClearance=min(drawingPipeline.tool_clearance(robot,model,qModel,cfg));
fprintf('Smallest estimated gripper clearance: %.1f mm.\n',toolClearance);
assert(toolClearance>=10,'Bonus:ToolClearance','Gripper clearance is only %.1f mm.',toolClearance);
assert(clearance>15,'Bonus:Clearance', ...
    'The arm passes within %.1f mm of the board surface.',clearance);
qSim=qPhysical.*simSign;


api=['F:\MRes\SURG70001\Example code\Example code\Joint control for ' ...
    'CoppeliaSim\Example joint control for CoppeliaSim'];
addpath(api); jar=fullfile(api,'jeromq-0.5.2.jar');
if ~any(strcmp(javaclasspath('-all'),jar)),javaaddpath(jar);end
% Connect to the simulator and prepare scene geometry and joint handles.
client=RemoteAPIClient('port',findSimPort()); sim=client.require('sim'); joints=zeros(1,6);
for joint=1:6,joints(joint)=sim.getObject(sprintf('/Mirobot/joint%d',joint));end
base=sim.getObject('/Mirobot'); flange=sim.getObject('/Mirobot/Mirobot_link7');
stopSimulation(sim,client);
disableLegacyBridge(sim,base);
old=zeros(1,6);for joint=1:6,old(joint)=sim.getJointPosition(joints(joint));end
[oldCyclic,oldIntervals]=applyPhysicalJointLimits(sim,joints,model,simSign);
infoTextVisible=sim.getBoolParam(sim.boolparam_infotext_visible);
cleanup=onCleanup(@()restoreScene(sim,client,joints,old,oldCyclic,oldIntervals,infoTextVisible));



qNowModel=old./simSign+model.thetaOffsets;
TworldBase=baseInWorld(sim,joints,robot,model,qNowModel,simSign);
scene=buildScene(sim,cfg,TworldBase,robot,model,qNowModel,flange);


for joint=1:6
    sim.setJointPosition(joints(joint),qSim(1,joint));
    sim.setJointTargetPosition(joints(joint),qSim(1,joint));
end
if preview
    param=sim.boolparam_dynamics_handling_enabled;
    dynamicsEnabled=sim.getBoolParam(param);
    dynamicsCleanup=onCleanup(@()sim.setBoolParam(param,dynamicsEnabled));
    sim.setBoolParam(param,false);
end
sim.setBoolParam(sim.boolparam_infotext_visible,false);
client.setStepping(true); sim.startSimulation(); pause(.2);
limits=deg2rad([90 600 5000]);
batchScript=createBatchScript(sim);
batchCleanup=onCleanup(@()removeBatchScript(sim,batchScript));
if ~preview,settle(client,sim,joints,qSim(1,:),limits,batchScript);end
dt=sim.getSimulationTimeStep();
fprintf('Drawing %d samples (%s)...\n',size(qSim,1),playback);
actualSim=zeros(size(qSim)); actualTip=zeros(size(tipCommand));
actualPenTiltDeg=zeros(size(penDown));
sampleTime=(0:size(qSim,1)-1).'*dt;
executionClock=tic;
sceneTipError=[]; inkOffset=0.4*cfg.normal;
% Replay each sample and measure the drawn tool path.
for sample=1:size(qSim,1)
    if preview
        actual=previewPose(sim,joints,qSim(sample,:),batchScript);
        client.step(true);
    else
        from=qSim(max(sample-1,1),:);
        limitDeg=.25;
        if isnan(trajectory.tiltDeg(sample)),limitDeg=1;end
        actual=dynamicPose(client,sim,joints,from,qSim(sample,:), ...
            limitDeg,limits,batchScript);
        sampleTime(sample)=sim.getSimulationTime();
    end
    actualSim(sample,:)=actual;
    T=getTransform(robot,actual./simSign+model.thetaOffsets,model.tcpName);
    actualTip(sample,:)=1000*T(1:3,4).';
    actualPenTiltDeg(sample)=acosd(max(-1,min(1,cfg.penAxis*T(1:3,3))));
    if mod(sample,20)==1
        P=poseToTform(numericRow(sim.getObjectPose(scene.pen,-1)));
        sceneTip=1000*(P(1:3,4)+P(1:3,3)*(cfg.penDropMm+cfg.penTailMm)/2000).';
        sceneTipError(end+1)=norm(sceneTip-1000*toWorld(TworldBase,actualTip(sample,:)));
    end
    if sample>1 && penDown(sample) && penDown(sample-1)
        a=toWorld(TworldBase,actualTip(sample-1,:)+inkOffset);
        b=toWorld(TworldBase,actualTip(sample,:)+inkOffset);
        sim.addDrawingObjectItem(scene.ink,[a b]);
    end
end

if ~preview,settle(client,sim,joints,qSim(end,:),limits,batchScript);end
executionWallSeconds=toc(executionClock);


actualPhysical=actualSim./simSign;
sampleTime=sampleTime-sampleTime(1);
planeDistance=(actualTip-cfg.boardCenterMm)*cfg.normal.';
metrics=evaluate(plan,cfg,actualTip,penDown,figureId,planeDistance);
fprintf('\n%-16s %10s %12s %12s\n','Figure','size (mm)','contour max','contour RMS');
for index=1:4
    m=metrics(index);
    fprintf('%-16s %4.0fx%-5.0f %9.2f mm %9.2f mm\n',m.name,m.sizeMm,m.contourMaxMm,m.contourRmsMm);
end
fprintf('Pen-down distance from paper: max %.2f mm (RMS %.2f mm).\n', ...
    max(abs(planeDistance(penDown))),rms(planeDistance(penDown)));
fprintf('Pen-down deviation from paper normal: %.1f–%.1f deg. Playback: %.1f s wall time.\n', ...
    min(actualPenTiltDeg(penDown)),max(actualPenTiltDeg(penDown)),executionWallSeconds);
fprintf('Scene pen tip vs model pen tip: max %.2f mm.\n',max(sceneTipError));
travel=isnan(trajectory.tiltDeg);
fprintf('Minimum pen height during moves between figures: %.1f mm.\n', ...
    min(planeDistance(travel)));

plotResults(cfg,plan,tipCommand,actualTip,penDown,figureId,metrics,evidence);
drawingPipeline.plot_simulation_joints(actualPhysical,sampleTime,evidence);
% Package the verified trajectory for later real-robot execution.
results=struct('cfg',cfg,'plan',plan,'tipCommand',tipCommand,'actualTip',actualTip, ...
    'planeDistance',planeDistance,'penDown',penDown,'figureId',figureId, ...
    'qPhysical',qPhysical,'actualPhysical',actualPhysical,'metrics',metrics, ...
    'penTiltDeg',trajectory.tiltDeg,'actualPenTiltDeg',actualPenTiltDeg, ...
    'timeStep',dt,'sampleTime',sampleTime,'sceneTipError',sceneTipError,'executionWallSeconds',executionWallSeconds, ...
    'playback',playback);
assert(max(abs(planeDistance(penDown)))<2,'Bonus:PaperTracking', ...
    'Pen-down tip left the paper plane by %.2f mm.',max(abs(planeDistance(penDown))));
assert(max([metrics.contourMaxMm])<2,'Bonus:Contour', ...
    'Drawn contour deviates from the plan by %.2f mm.',max([metrics.contourMaxMm]));
if cfg.penNormal || setup=="upright"
    assert(max(actualPenTiltDeg(penDown))<=cfg.maxPenTiltDeg,'Bonus:Tilt', ...
        'Pen-down tilt reached %.2f deg (limit %.1f deg).', ...
        max(actualPenTiltDeg(penDown)),cfg.maxPenTiltDeg);
end
save(fullfile(evidence,'bonus_coppeliasim_results.mat'),'-struct','results');
fprintf('CoppeliaSim drawing completed; evidence saved to %s\n',evidence);


% Restore simulation settings before exporting the finished scene.
clear batchCleanup
clear cleanup
if preview,clear dynamicsCleanup;end
for index=1:4
    inkMesh(sim,cfg,TworldBase,actualTip,penDown&figureId==index,index,scene.paper);
end
sceneFile=fullfile(root,[sceneStem '.ttt']);
if isfile(sceneFile)
    sceneFile=fullfile(root,[sceneStem '_' char(datetime('now','Format','yyyyMMdd_HHmmss')) '.ttt']);
end
assert(sim.getSimulationState()==sim.simulation_stopped,'Bonus:Save','Simulation did not stop; scene not saved.');
if setup=="upright"


    applyPhysicalJointLimits(sim,joints,model,simSign);
    poseRow=find(penDown,1);
    for joint=1:6
        sim.setJointPosition(joints(joint),actualSim(poseRow,joint));
        sim.setJointTargetPosition(joints(joint),actualSim(poseRow,joint));
    end
end
sim.saveScene(sceneFile);
assert(isfile(sceneFile),'Bonus:Save','CoppeliaSim did not write the scene file.');
fprintf('Scene saved to %s\n',sceneFile);
end


% Estimate how closely the arm approaches the drawing board.
function clearance=armClearance(robot,model,q,cfg)


names=[model.bodyNames(2:6) {model.tcpName}];
clearance=inf; half=cfg.boardWidthMm/2;
for sample=1:5:size(q,1)
    for k=1:numel(names)-1
        T=getTransform(robot,q(sample,:),names{k}); p=1000*T(1:3,4).';
        rel=p-cfg.boardCenterMm; s=rel*cfg.vAxis.'; t=rel*cfg.uAxis.';
        if abs(t)<=half && s>-cfg.paperSizeMm(2)/2 && s<cfg.boardSlopeLengthMm
            clearance=min(clearance,rel*cfg.normal.');
        end
    end
end
end


% Compute the simulator transform from robot base to world.
function T=baseInWorld(sim,joints,robot,model,qModel,simSign)
T1=poseToTform(numericRow(sim.getObjectPose(joints(1),-1)));
T2=poseToTform(numericRow(sim.getObjectPose(joints(2),-1)));
M1=getTransform(robot,qModel,model.bodyNames{1});
M2=getTransform(robot,qModel,model.bodyNames{2});
Bm=axisBasis(M1(1:3,3),M2(1:3,3));
Bc=axisBasis(simSign(1)*T1(1:3,3),simSign(2)*T2(1:3,3));
T=[Bc*Bm.',T1(1:3,4);0 0 0 1];
end

% Create the paper, board, and pen objects for the drawing test.
function scene=buildScene(sim,cfg,TworldBase,robot,model,qModel,flange)
for alias=["BonusBoard","BonusPaper","BonusLegL","BonusLegR","BonusPen","BonusGripper","BonusInk1","BonusInk2","BonusInk3","BonusInk4"]
    try
        sim.removeObjects({sim.getObject("/"+alias)});
    catch
    end
end


R=[cfg.uAxis(:) cfg.vAxis(:) cfg.normal(:)];
assert(abs(det(R)-1)<1e-9,'Bonus:Frame','Board frame is not a rotation.');
L=cfg.boardSlopeLengthMm; th=cfg.boardThicknessMm;
lowEdge=cfg.boardLowEdgeCenterMm;
boardCentre=lowEdge+L/2*cfg.vAxis+th/2*cfg.normal;
scene.board=cuboid(sim,'BonusBoard',[cfg.boardWidthMm L th],TworldBase, ...
    R,boardCentre,[.72 .55 .36]);
scene.paper=cuboid(sim,'BonusPaper',[cfg.paperSizeMm .3],TworldBase, ...
    R,cfg.boardCenterMm+.15*cfg.normal,[.97 .97 .97]);
highEdge=lowEdge+L*cfg.vAxis;
for side=[-1 1]
    contact=highEdge-side*(cfg.boardWidthMm/2-10)*cfg.uAxis;
    legHeight=contact(3)-cfg.tableZMm;
    centre=[contact(1)-6 contact(2) cfg.tableZMm+legHeight/2];
    name="BonusLeg"+string(char('L'*(side<0)+'R'*(side>0)));
    cuboid(sim,name,[12 20 legHeight],TworldBase,eye(3),centre,[.1 .1 .1]);
end

Ttip=getTransform(robot,qModel,model.tcpName); Ttip(1:3,4)=1000*Ttip(1:3,4);
penLength=cfg.penDropMm+cfg.penTailMm;
penCentre=Ttip(1:3,4).'-penLength/2*Ttip(1:3,3).';
scene.pen=sim.createPrimitiveShape(sim.primitiveshape_cylinder, ...
    [.009 .009 penLength/1000],16);
sim.setObjectAlias(scene.pen,'BonusPen');
setColour(sim,scene.pen,[.15 .2 .75]);
sim.setObjectPose(scene.pen,tformToPose(TworldBase*[Ttip(1:3,1:3) penCentre(:)/1000;0 0 0 1]),-1);
sim.setObjectParent(scene.pen,flange,true);
setRespondable(sim,scene.pen);

T6=getTransform(robot,qModel,'link6'); gripLength=67;
centre=1000*T6(1:3,4).'+gripLength/2*T6(1:3,3).';
if cfg.gripperFitted
scene.gripper=cuboid(sim,'BonusGripper',[24 40 gripLength],TworldBase,T6(1:3,1:3),centre,[.2 .2 .2]);
sim.setObjectParent(scene.gripper,flange,true);
else
bar=cuboid(sim,'BonusGripper',[cfg.penOffsetMm+18 40 20],TworldBase,T6(1:3,1:3), ...
    1000*T6(1:3,4).'+(cfg.penOffsetMm+18)/2*T6(1:3,1).'+10*T6(1:3,3).',[.2 .2 .2]);
sim.setObjectParent(bar,flange,true);
end

scene.ink=sim.addDrawingObject(sim.drawing_lines,3,0,scene.paper,200000,[.05 .1 .55]);
end

% Create and position a box in the scene.
function handle=cuboid(sim,alias,sizeMm,TworldBase,R,centreMm,colour)

handle=sim.createPrimitiveShape(sim.primitiveshape_cuboid,sizeMm/1000,16);
sim.setObjectAlias(handle,alias);
sim.setObjectPose(handle,tformToPose(TworldBase*[R centreMm(:)/1000;0 0 0 1]),-1);
setColour(sim,handle,colour); setRespondable(sim,handle);
end

% Set the visual colour of a scene object.
function setColour(sim,handle,colour)
try
    sim.setShapeColor(handle,NaN,sim.colorcomponent_ambient_diffuse,colour);
catch
end
end

% Enable contact response for a simulation shape.
function setRespondable(sim,handle)

try
    sim.setObjectInt32Param(handle,sim.shapeintparam_respondable,0);
    sim.setObjectInt32Param(handle,sim.shapeintparam_static,1);
catch
end
end

% Map points from the robot base to the simulator world.
function p=toWorld(TworldBase,pointMm)
q=TworldBase*[pointMm(:)/1000;1]; p=q(1:3).';
end


% Measure drawing shape, contour, and paper-plane errors.
function metrics=evaluate(plan,cfg,actualTip,penDown,figureId,planeDistance)
metrics=repmat(struct('name',"",'sizeMm',[0 0],'contourMaxMm',0, ...
    'contourRmsMm',0,'planeMaxMm',0),1,4);
for index=1:4
    mask=penDown&figureId==index;
    rel=actualTip(mask,:)-cfg.boardCenterMm;
    uv=[rel*cfg.uAxis.' rel*cfg.vAxis.'];
    strokes=plan.figures(index).strokesUv; distance=inf(size(uv,1),1);
    for k=1:numel(strokes)
        distance=min(distance,pointToPolyline(uv,strokes{k}));
    end
    metrics(index).name=plan.figures(index).name;
    metrics(index).sizeMm=max(uv)-min(uv);
    metrics(index).contourMaxMm=max(distance);
    metrics(index).contourRmsMm=rms(distance);
    metrics(index).planeMaxMm=max(abs(planeDistance(mask)));
end
end

% Measure the distances from points to the closest stroke segments.
function d=pointToPolyline(points,line)
a=line(1:end-1,:); ab=diff(line); len2=max(sum(ab.^2,2),eps);
d=zeros(size(points,1),1);
for k=1:size(points,1)
    t=min(max(sum((points(k,:)-a).*ab,2)./len2,0),1);
    d(k)=sqrt(min(sum((a+t.*ab-points(k,:)).^2,2)));
end
end

% Plot the recorded motion from the saved log.
function plotResults(cfg,plan,command,actual,penDown,figureId,metrics,evidence)
colours=lines(4);
flat=figure('Color','white','Name','Bonus Group B paper layout','Position',[100 100 1100 650]);
hold on
rectangle('Position',[-cfg.paperSizeMm/2,cfg.paperSizeMm],'FaceColor','white', ...
    'EdgeColor',[.25 .25 .25],'LineWidth',1.5);
for index=1:4
    for k=1:numel(plan.figures(index).strokesUv)
        uv=plan.figures(index).strokesUv{k};
        plot(uv(:,1),uv(:,2),'--','Color',[.6 .6 .6],'LineWidth',1,'HandleVisibility','off');
    end
    rel=strokeRuns(actual,penDown&figureId==index)-cfg.boardCenterMm;
    plot(rel*cfg.uAxis.',rel*cfg.vAxis.','Color',colours(index,:),'LineWidth',2, ...
        'DisplayName',sprintf('%s  %.0fx%.0f mm, contour err %.2f mm', ...
        metrics(index).name,metrics(index).sizeMm,metrics(index).contourMaxMm));
end
axis equal; grid on; xlim([-155 155]); ylim([-112 112]);
xlabel('Across the sheet u (mm)'); ylabel('Up the slope v (mm)  (robot side at bottom)');
title('Group B Drawing Paths on the A4 Sheet');
subtitle('Dashed lines: planned paths   |   Solid lines: simulated strokes');
legend('Location','southoutside','NumColumns',2); drawnow
exportgraphics(flat,fullfile(evidence,'bonus_group_b_paper_paths.png'),'Resolution',300);

trajectory=figure('Color','white','Name','Bonus CoppeliaSim pen path','Position',[100 100 1000 700]);
hold on
patch('Vertices',plan.paperXyz(1:4,:),'Faces',[1 2 3 4],'FaceColor',[.96 .96 .94], ...
    'FaceAlpha',.8,'EdgeColor',[.3 .3 .3], ...
    'DisplayName',sprintf('A4 sheet (%.0f deg tilt)',cfg.boardTiltDeg));
plot3(command(:,1),command(:,2),command(:,3),'r--','LineWidth',.8, ...
    'DisplayName','Commanded pen tip');
plot3(actual(~penDown,1),actual(~penDown,2),actual(~penDown,3),'b.','MarkerSize',3, ...
    'DisplayName','Pen up (measured)');
for index=1:4
    runs=strokeRuns(actual,penDown&figureId==index);
    plot3(runs(:,1),runs(:,2),runs(:,3),'Color',colours(index,:), ...
        'LineWidth',2.3,'DisplayName',plan.figures(index).name);
end
plot3(0,0,0,'k^','MarkerFaceColor','k','DisplayName','Robot base');
axis equal; grid on; view(-120,28); xlabel('X (mm)'); ylabel('Y (mm)'); zlabel('Z (mm)');
title('Three-Dimensional Path Traced by the Robot Tip');
legend('Location','eastoutside'); drawnow
exportgraphics(trajectory,fullfile(evidence,'bonus_coppeliasim_pen_path.png'),'Resolution',300);
end

% Separate a stroke mask into consecutive drawing runs.
function points=strokeRuns(points,mask)


points(~mask,:)=NaN;
points=points(find(mask,1):find(mask,1,'last'),:);
end


% Find the local CoppeliaSim remote API port.
function port=findSimPort()


port=str2double(getenv('BONUS_SIM_PORT'));
if ~isnan(port), fprintf('Using CoppeliaSim on port %d.\n',port); return; end
[~,text]=system('netstat -ano -p tcp'); port=[];
for candidate=23000:23009
    if ~isempty(regexp(text,sprintf(':%d\\s+\\S+\\s+LISTENING',candidate),'once'))
        port(end+1)=candidate;
    end
end
assert(~isempty(port),'Bonus:Port','No CoppeliaSim ZeroMQ server found on ports 23000-23009.');
assert(isscalar(port),'Bonus:Port','Several CoppeliaSim instances found (ports %s). Close the extra ones.',mat2str(port));
fprintf('Using CoppeliaSim on port %d.\n',port);
end

% Save the drawn strokes as visible scene geometry.
function inkMesh(sim,cfg,TworldBase,tip,mask,index,paper)

first=find(mask(1:end-1)&mask(2:end)); vertices=zeros(0,3); faces=zeros(0,3);
for k=first(:).'
    a=tip(k,:); b=tip(k+1,:); d=b-a; if norm(d)<1e-6, continue; end
    d=d/norm(d); w=.6*cross(cfg.normal,d);
    quad=[a-w;a+w;b+w;b-w]; h=(quad-cfg.boardCenterMm)*cfg.normal.';
    quad=quad+(.6-h).*cfg.normal;
    base=size(vertices,1);
    for v=1:4, vertices(end+1,:)=toWorld(TworldBase,quad(v,:)); end
    faces=[faces;base+[0 2 1;0 3 2;0 1 2;0 2 3]];
end
handle=sim.createShape(0,0,reshape(vertices.',1,[]),int32(reshape(faces.',1,[])));
sim.setObjectAlias(handle,sprintf('BonusInk%d',index));
setColour(sim,handle,[.05 .1 .55]); setRespondable(sim,handle);
sim.setObjectParent(handle,paper,true);
end
% Stop CoppeliaSim and wait for its stopped state.
function stopSimulation(sim,client)



if sim.getSimulationState()==sim.simulation_stopped, return; end
client.setStepping(true); sim.stopSimulation();
for step=1:200
    if sim.getSimulationState()==sim.simulation_stopped, break; end
    client.step(true);
end
client.setStepping(false);
assert(sim.getSimulationState()==sim.simulation_stopped,'Bonus:Stop', ...
    'CoppeliaSim simulation could not be stopped.');
end

% Install the Lua helpers used for batched simulation I/O.
function script=createBatchScript(sim)

script=[]; handle=[];
try
    code=strjoin([
        "local sim=require('sim')"
        "function bonusSet(joints, targets, limits)"
        "    for j,h in ipairs(joints) do sim.setJointTargetPosition(h, targets[j], limits) end"
        "    return #joints"
        "end"
        "function bonusRead(joints)"
        "    local positions={}"
        "    for j,h in ipairs(joints) do positions[j]=sim.getJointPosition(h) end"
        "    return positions"
        "end"
        "function bonusPose(joints, positions)"
        "    for j,h in ipairs(joints) do sim.setJointPosition(h, positions[j]) end"
        "    return bonusRead(joints)"
        "end"],newline);
    handle=sim.createScript(sim.scripttype_customization,char(code));
    sim.initScript(handle);
    script=handle;
catch
    removeBatchScript(sim,handle);
end
end

% Remove the temporary simulator helper script.
function removeBatchScript(sim,script)
if ~isempty(script) && script>=0
    sim.removeObjects({script});
end
end

% Send joint targets to the simulator.
function setTargets(sim,joints,target,limits,script)
if isempty(joints),return;end
if isempty(script)
    for j=1:numel(joints)
        sim.setJointTargetPosition(joints(j),target(j),limits);
    end
    return
end
count=sim.callScriptFunction('bonusSet',script,num2cell(joints), ...
    num2cell(target),num2cell(limits));
assert(count==numel(joints),'Bonus:BatchWrite','CoppeliaSim did not apply the joint targets.');
end

% Read the current simulated joint positions.
function actual=readJoints(sim,joints,script)
if isempty(script)
    actual=zeros(size(joints));
    for j=1:numel(joints),actual(j)=sim.getJointPosition(joints(j));end
    return
end
value=sim.callScriptFunction('bonusRead',script,num2cell(joints));
actual=numericRow(value);
assert(numel(actual)==numel(joints),'Bonus:BatchRead','Unexpected joint feedback size.');
end

% Apply a preview pose without advancing physical dynamics.
function actual=previewPose(sim,joints,target,script)
if isempty(script)
    for j=1:numel(joints),sim.setJointPosition(joints(j),target(j));end
    actual=readJoints(sim,joints,script);
else
    value=sim.callScriptFunction('bonusPose',script,num2cell(joints),num2cell(target));
    actual=numericRow(value);
end
end

% Advance the dynamic simulation toward a joint target.
function actual=dynamicPose(client,sim,joints,from,target,limitDeg,limits,script)

delta=target-from;
moving=abs(delta)>1e-12;
steps=ceil(rad2deg(max(abs(delta)))/limitDeg);
for part=1:steps
    next=from+delta*part/steps;
    setTargets(sim,joints(moving),next(moving),limits,script);
    client.step(true);
end
actual=readJoints(sim,joints,script);
for extra=1:8
    if max(abs(actual-target))<deg2rad(.04),break;end
    client.step(true);
    actual=readJoints(sim,joints,script);
end
end

% Step the simulator until the joints settle.
function settle(client,sim,joints,target,limits,script)
setTargets(sim,joints,target,limits,script);
for step=1:400
    client.step(true); actual=readJoints(sim,joints,script);
    error=atan2(sin(actual-target),cos(actual-target));
    if max(abs(error))<deg2rad(.2),return;end
end
error('Bonus:CoppeliaInitial','CoppeliaSim could not reach the requested pose.');
end

% Disable the scene's physical serial bridge during simulation.
function disableLegacyBridge(sim,base)



script=sim.getScriptAssociatedWithObject(base);if script<0,return;end
text=string(sim.getScriptStringParam(script,sim.scriptstringparam_text));
if contains(text,'sim.serialOpen')||contains(text,'socket')
    sim.setObjectInt32Param(script,sim.scriptintparam_enabled,0);
    sim.setScriptStringParam(script,sim.scriptstringparam_text,'-- COM8 bridge removed');
    text=string(sim.getScriptStringParam(script,sim.scriptstringparam_text));
    assert(~contains(text,'serialOpen')&&~contains(text,'serialSend'),'Bonus:Bridge', ...
        'The COM8 bridge could not be removed; refusing to simulate.');
    fprintf('COM8 bridge removed from the loaded scene (verified).\n');
end
end
% Apply the physical robot joint limits to the scene.
function [oldCyclic,oldIntervals]=applyPhysicalJointLimits(sim,joints,model,signs)


oldCyclic=false(1,6);oldIntervals=zeros(6,2);
for joint=1:6
    [cyclic,interval]=sim.getJointInterval(joints(joint));
    if iscell(cyclic),cyclic=cyclic{1};end
    oldCyclic(joint)=logical(cyclic);
    oldIntervals(joint,:)=numericRow(interval);
    planningLimits=deg2rad(model.planningJointLimitsDeg(joint,:));
    limits=sort(signs(joint)*planningLimits);
    sim.setJointInterval(joints(joint),false,[limits(1),diff(limits)]);
end
end

% Restore joint limits, positions, and display settings after playback.
function restoreScene(sim,client,joints,old,oldCyclic,oldIntervals,infoTextVisible)
try
    stopSimulation(sim,client);
    sim.setBoolParam(sim.boolparam_infotext_visible,infoTextVisible);
    for joint=1:6
        sim.setJointPosition(joints(joint),old(joint));
        sim.setJointInterval(joints(joint),oldCyclic(joint),oldIntervals(joint,:));
    end
catch
end
end

% Unpack simulator numbers into a row vector.
function row=numericRow(value)
if iscell(value), row=cellfun(@double,value); else, row=double(value); end
row=row(:).';
end

% Convert a simulator position and quaternion to a transform.
function T=poseToTform(pose)
T=[quat2rotm([pose(7) pose(4:6)]) pose(1:3).';0 0 0 1];
end

% Convert a transform to the simulator pose format.
function pose=tformToPose(T)
q=rotm2quat(T(1:3,1:3)); pose=[T(1:3,4).' q(2:4) q(1)];
end

% Build an orthonormal basis from two input axes.
function B=axisBasis(z1,z2)
e1=z1/norm(z1); e2=z2-e1*dot(e1,z2); e2=e2/norm(e2); B=[e1,e2,cross(e1,e2)];
end
