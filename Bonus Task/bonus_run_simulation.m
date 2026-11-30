function results=bonus_run_simulation()
%BONUS_RUN_SIMULATION Draw the Group B figures on the inclined board in CoppeliaSim.
%
% 1. Plans the four figures on the A4 sheet (bonus_generate_paths).
% 2. Solves the pen-tip path with the Task I mDH model (pen normal to the
%    paper, rotation about the pen axis left free).
% 3. Builds the 15-degree board, the A4 sheet, the two support legs and a
%    pen in the open Mirobot scene, aligned to the robot base.
% 4. Drives the six joints in stepping mode, reads the joints back every
%    step, inks the paper with the measured pen-tip trace, and reports
%    contact, straightness and contour errors per figure.
% The board, sheet, ink and pen are left in the scene for inspection and
% are replaced on the next run.
clc; close all; fprintf('Bonus Task VI: CoppeliaSim drawing started.\n');
root=fileparts(mfilename('fullpath'));
evidence=fullfile(root,'evidence'); if ~isfolder(evidence),mkdir(evidence);end
addpath(fullfile(fileparts(root),'Task1'));

[cfg,plan]=bonus_generate_paths();
[~,robot,model]=build_mirobot_mdh(cfg.penLengthMm,"drawn_physical_v2");
simSign=[1 -1 -1 1 -1 -1];          % physical -> CoppeliaSim joint sense (Task I)

%% Offline plan: path, IK and safety checks
fprintf('Planning the joint trajectory (pen within %.0f deg of the paper normal):\n', ...
    cfg.maxPenTiltDeg);
trajectory=bonus_plan_joint_path(robot,model,plan,cfg);
qModel=trajectory.q; tipCommand=trajectory.tip;
penDown=trajectory.penDown; figureId=trajectory.figureId;
qPhysical=qModel-model.thetaOffsets;
jointStep=rad2deg(max(abs(diff(qPhysical)),[],1));
fprintf('Largest joint change between samples: %s deg.\n',mat2str(jointStep,2));
assert(max(jointStep(:))<10,'Bonus:BranchJump', ...
    'The IK solution jumps %.1f deg between neighbouring samples.',max(jointStep(:)));
clearance=armClearance(robot,model,qModel,cfg);
fprintf('Smallest arm-to-board clearance (joint frames): %.1f mm.\n',clearance);
assert(clearance>15,'Bonus:Clearance', ...
    'The arm passes within %.1f mm of the board surface.',clearance);
qSim=qPhysical.*simSign;

%% Connect to CoppeliaSim
api=['F:\MRes\SURG70001\Example code\Example code\Joint control for ' ...
    'CoppeliaSim\Example joint control for CoppeliaSim'];
addpath(api); jar=fullfile(api,'jeromq-0.5.2.jar');
if ~any(strcmp(javaclasspath('-all'),jar)),javaaddpath(jar);end
client=RemoteAPIClient(); sim=client.require('sim'); joints=zeros(1,6);
for joint=1:6,joints(joint)=sim.getObject(sprintf('/Mirobot/joint%d',joint));end
base=sim.getObject('/Mirobot'); flange=sim.getObject('/Mirobot/Mirobot_link7');
stopSimulation(sim,client);
disableLegacyBridge(sim,base);
old=zeros(1,6);for joint=1:6,old(joint)=sim.getJointPosition(joints(joint));end
[oldCyclic,oldIntervals]=applyPhysicalJointLimits(sim,joints,model,simSign);
cleanup=onCleanup(@()restoreScene(sim,client,joints,old,oldCyclic,oldIntervals));

% Model base frame expressed in the CoppeliaSim world (same construction as
% the Task I validation: joint-1 origin plus the J1/J2 axis directions).
qNowModel=old./simSign+model.thetaOffsets;
TworldBase=baseInWorld(sim,joints,robot,model,qNowModel,simSign);
scene=buildScene(sim,cfg,TworldBase,robot,model,qNowModel,flange);

%% Execute
for joint=1:6
    sim.setJointPosition(joints(joint),qSim(1,joint));
    sim.setJointTargetPosition(joints(joint),qSim(1,joint));
end
client.setStepping(true); sim.startSimulation(); pause(.2);
limits=deg2rad([90 600 5000]);           % max vel, accel, jerk per joint
settle(client,sim,joints,qSim(1,:),limits);
dt=sim.getSimulationTimeStep();
fprintf('Drawing %d samples (%.0f s of simulated time)...\n', ...
    size(qSim,1),size(qSim,1)*dt);
actualSim=zeros(size(qSim)); actualTip=zeros(size(tipCommand));
inkOffset=0.4*cfg.normal;                % draw ink just above the sheet
for sample=1:size(qSim,1)
    for joint=1:6
        sim.setJointTargetPosition(joints(joint),qSim(sample,joint),limits);
    end
    client.step(true);
    for joint=1:6,actualSim(sample,joint)=sim.getJointPosition(joints(joint));end
    T=getTransform(robot,actualSim(sample,:)./simSign+model.thetaOffsets,model.tcpName);
    actualTip(sample,:)=1000*T(1:3,4).';
    if sample>1 && penDown(sample) && penDown(sample-1)
        a=toWorld(TworldBase,actualTip(sample-1,:)+inkOffset);
        b=toWorld(TworldBase,actualTip(sample,:)+inkOffset);
        sim.addDrawingObjectItem(scene.ink,[a b]);
    end
end
% Let the arm finish the last segment, then lift clear of the paper.
settle(client,sim,joints,qSim(end,:),limits);

%% Evaluate
actualPhysical=actualSim./simSign;
planeDistance=(actualTip-cfg.boardCenterMm)*cfg.normal.';
metrics=evaluate(plan,cfg,actualTip,penDown,figureId,planeDistance);
fprintf('\n%-16s %10s %12s %12s\n','Figure','size (mm)','contour max','contour RMS');
for index=1:4
    m=metrics(index);
    fprintf('%-16s %4.0fx%-5.0f %9.2f mm %9.2f mm\n',m.name,m.sizeMm,m.contourMaxMm,m.contourRmsMm);
end
fprintf('Pen-down distance from paper: max %.2f mm (RMS %.2f mm).\n', ...
    max(abs(planeDistance(penDown))),rms(planeDistance(penDown)));
travel=isnan(trajectory.tiltDeg);
fprintf('Minimum pen height during moves between figures: %.1f mm.\n', ...
    min(planeDistance(travel)));

plotResults(cfg,plan,tipCommand,actualTip,penDown,figureId,metrics,evidence);
results=struct('cfg',cfg,'plan',plan,'tipCommand',tipCommand,'actualTip',actualTip, ...
    'planeDistance',planeDistance,'penDown',penDown,'figureId',figureId, ...
    'qPhysical',qPhysical,'actualPhysical',actualPhysical,'metrics',metrics, ...
    'penTiltDeg',trajectory.tiltDeg,'timeStep',dt);
save(fullfile(evidence,'bonus_coppeliasim_results.mat'),'-struct','results');
assert(max(abs(planeDistance(penDown)))<2,'Bonus:PaperTracking', ...
    'Pen-down tip left the paper plane by %.2f mm.',max(abs(planeDistance(penDown))));
assert(max([metrics.contourMaxMm])<2,'Bonus:Contour', ...
    'Drawn contour deviates from the plan by %.2f mm.',max([metrics.contourMaxMm]));
fprintf('CoppeliaSim drawing completed; evidence saved to %s\n',evidence);
end

%% Offline checks ---------------------------------------------------------
function clearance=armClearance(robot,model,q,cfg)
% Height of every joint-frame origin (J2..flange) above the board plane
% wherever it lies over the board footprint.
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

%% Scene construction -----------------------------------------------------
function T=baseInWorld(sim,joints,robot,model,qModel,simSign)
T1=poseToTform(numericRow(sim.getObjectPose(joints(1),-1)));
T2=poseToTform(numericRow(sim.getObjectPose(joints(2),-1)));
M1=getTransform(robot,qModel,model.bodyNames{1});
M2=getTransform(robot,qModel,model.bodyNames{2});
Bm=axisBasis(M1(1:3,3),M2(1:3,3));
Bc=axisBasis(simSign(1)*T1(1:3,3),simSign(2)*T2(1:3,3));
T=[Bc*Bm.',T1(1:3,4);0 0 0 1];
end

function scene=buildScene(sim,cfg,TworldBase,robot,model,qModel,flange)
for alias=["BonusBoard","BonusPaper","BonusLegL","BonusLegR","BonusPen"]
    try
        sim.removeObjects({sim.getObject("/"+alias)});
    catch
    end
end
% Board frame in the base frame; (u, v, n) is right-handed by construction
% in bonus_generate_paths (a reflection would give a garbage quaternion).
R=[cfg.uAxis(:) cfg.vAxis(:) cfg.normal(:)];
assert(abs(det(R)-1)<1e-9,'Bonus:Frame','Board frame is not a rotation.');
L=cfg.boardSlopeLengthMm; th=cfg.boardThicknessMm;
lowEdge=[cfg.boardLowEdgeXMm 0 cfg.tableZMm];
boardCentre=lowEdge+L/2*cfg.vAxis+th/2*cfg.normal;
scene.board=cuboid(sim,'BonusBoard',[cfg.boardWidthMm L th],TworldBase, ...
    R,boardCentre,[.72 .55 .36]);
scene.paper=cuboid(sim,'BonusPaper',[cfg.paperSizeMm .3],TworldBase, ...
    R,cfg.boardCenterMm+.15*cfg.normal,[.97 .97 .97]);
highEdge=lowEdge+L*cfg.vAxis;
legHeight=highEdge(3)-cfg.tableZMm;
for side=[-1 1]
    centre=[highEdge(1)-6 side*(cfg.boardWidthMm/2-10) cfg.tableZMm+legHeight/2];
    name="BonusLeg"+string(char('L'*(side<0)+'R'*(side>0)));
    cuboid(sim,name,[12 20 legHeight],TworldBase,eye(3),centre,[.1 .1 .1]);
end
% Pen: a cylinder from the tip back toward the flange, fixed to link 7.
Ttip=getTransform(robot,qModel,model.tcpName); Ttip(1:3,4)=1000*Ttip(1:3,4);
penCentre=Ttip(1:3,4).'-cfg.penLengthMm/2*Ttip(1:3,3).';
scene.pen=sim.createPrimitiveShape(sim.primitiveshape_cylinder, ...
    [.009 .009 cfg.penLengthMm/1000],16);
sim.setObjectAlias(scene.pen,'BonusPen');
setColour(sim,scene.pen,[.15 .2 .75]);
sim.setObjectPose(scene.pen,tformToPose(TworldBase*[Ttip(1:3,1:3) penCentre(:)/1000;0 0 0 1]),-1);
sim.setObjectParent(scene.pen,flange,true);
setRespondable(sim,scene.pen);
% Ink: line segments attached to the paper (removed with it next run).
scene.ink=sim.addDrawingObject(sim.drawing_lines,3,0,scene.paper,200000,[.05 .1 .55]);
end

function handle=cuboid(sim,alias,sizeMm,TworldBase,R,centreMm,colour)
% Options 16 = static shape; respondable flag cleared afterwards.
handle=sim.createPrimitiveShape(sim.primitiveshape_cuboid,sizeMm/1000,16);
sim.setObjectAlias(handle,alias);
sim.setObjectPose(handle,tformToPose(TworldBase*[R centreMm(:)/1000;0 0 0 1]),-1);
setColour(sim,handle,colour); setRespondable(sim,handle);
end

function setColour(sim,handle,colour)
try
    sim.setShapeColor(handle,NaN,sim.colorcomponent_ambient_diffuse,colour);
catch
end
end

function setRespondable(sim,handle)
% Visual-only props: never let them push the robot in the physics engine.
try
    sim.setObjectInt32Param(handle,sim.shapeintparam_respondable,0);
    sim.setObjectInt32Param(handle,sim.shapeintparam_static,1);
catch
end
end

function p=toWorld(TworldBase,pointMm)
q=TworldBase*[pointMm(:)/1000;1]; p=q(1:3).';
end

%% Evaluation and plots ----------------------------------------------------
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

function d=pointToPolyline(points,line)
a=line(1:end-1,:); ab=diff(line); len2=max(sum(ab.^2,2),eps);
d=zeros(size(points,1),1);
for k=1:size(points,1)
    t=min(max(sum((points(k,:)-a).*ab,2)./len2,0),1);
    d(k)=sqrt(min(sum((a+t.*ab-points(k,:)).^2,2)));
end
end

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
title('A4 sheet: planned (grey dashed) vs CoppeliaSim drawn strokes');
legend('Location','southoutside','NumColumns',2); drawnow
exportgraphics(flat,fullfile(evidence,'bonus_group_b_paper_paths.png'),'Resolution',300);

trajectory=figure('Color','white','Name','Bonus CoppeliaSim pen path','Position',[100 100 1000 700]);
hold on
patch('Vertices',plan.paperXyz(1:4,:),'Faces',[1 2 3 4],'FaceColor',[.96 .96 .94], ...
    'FaceAlpha',.8,'EdgeColor',[.3 .3 .3],'DisplayName','A4 sheet (15 deg)');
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
title(sprintf('CoppeliaSim pen-tip trajectory on the %.0f-degree board',cfg.boardTiltDeg));
legend('Location','eastoutside'); drawnow
exportgraphics(trajectory,fullfile(evidence,'bonus_coppeliasim_pen_path.png'),'Resolution',300);
end

function points=strokeRuns(points,mask)
% Keep the masked samples and insert a NaN row wherever the pen lifted,
% so plots do not join separate strokes with a false line.
points(~mask,:)=NaN;
points=points(find(mask,1):find(mask,1,'last'),:);
end

%% CoppeliaSim helpers -----------------------------------------------------
function stopSimulation(sim,client)
% A run that crashed in stepping mode leaves the simulation waiting for
% steps that never come, and stopSimulation then blocks. Take over
% stepping and advance it until the stop completes.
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

function settle(client,sim,joints,target,limits)
for step=1:400
    for joint=1:6,sim.setJointTargetPosition(joints(joint),target(joint),limits);end
    client.step(true); actual=zeros(1,6);
    for joint=1:6,actual(joint)=sim.getJointPosition(joints(joint));end
    error=atan2(sin(actual-target),cos(actual-target));
    if max(abs(error))<deg2rad(.2),return;end
end
error('Bonus:CoppeliaInitial','CoppeliaSim could not reach the requested pose.');
end

function disableLegacyBridge(sim,base)
script=sim.getScriptAssociatedWithObject(base);if script<0,return;end
text=string(sim.getScriptStringParam(script,sim.scriptstringparam_text));
if contains(text,'sim.serialOpen')||contains(text,'socket')
    sim.setObjectInt32Param(script,sim.scriptintparam_enabled,0);
end
end

function [oldCyclic,oldIntervals]=applyPhysicalJointLimits(sim,joints,model,signs)
% Match the scene joint intervals to the physical Mirobot limits so that
% CoppeliaSim cannot clamp a joint that MATLAB is commanding legally.
oldCyclic=false(1,6);oldIntervals=zeros(6,2);
for joint=1:6
    [cyclic,interval]=sim.getJointInterval(joints(joint));
    if iscell(cyclic),cyclic=cyclic{1};end
    oldCyclic(joint)=logical(cyclic);
    oldIntervals(joint,:)=numericRow(interval);
    physical=model.jointLimits(joint,:);
    if signs(joint)>0, limits=physical; else, limits=[-physical(2),-physical(1)]; end
    sim.setJointInterval(joints(joint),false,[limits(1),diff(limits)]);
end
end

function restoreScene(sim,client,joints,old,oldCyclic,oldIntervals)
try
    stopSimulation(sim,client);
    for joint=1:6
        sim.setJointPosition(joints(joint),old(joint));
        sim.setJointInterval(joints(joint),oldCyclic(joint),oldIntervals(joint,:));
    end
catch
end
end

function row=numericRow(value)
if iscell(value), row=cellfun(@double,value); else, row=double(value); end
row=row(:).';
end

function T=poseToTform(pose)
T=[quat2rotm([pose(7) pose(4:6)]) pose(1:3).';0 0 0 1];
end

function pose=tformToPose(T)
q=rotm2quat(T(1:3,1:3)); pose=[T(1:3,4).' q(2:4) q(1)];
end

function B=axisBasis(z1,z2)
e1=z1/norm(z1); e2=z2-e1*dot(e1,z2); e2=e2/norm(e2); B=[e1,e2,cross(e1,e2)];
end
