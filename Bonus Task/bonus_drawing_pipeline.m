function drawingPipeline = bonus_drawing_pipeline()
% Expose the shared drawing, robot modelling, planning, and plotting functions.
drawingPipeline.build_robot = @bonus_build_robot;
drawingPipeline.generate_paths = @bonus_generate_paths;
drawingPipeline.plan_normal = @bonus_plan_normal;
drawingPipeline.plan_planar = @bonus_plan_planar;
drawingPipeline.plot_simulation_joints = @bonus_plot_simulation_joints;
drawingPipeline.tool_clearance = @bonus_tool_clearance;
end

% Insert approach, drawing, and lifted travel blocks between strokes.
function blocks=bonus_build_motion_path(plan,cfg)










blocks=repmat(struct('tip',[],'penDown',[],'figure',0),1,numel(plan.figures));
n=cfg.normal; ds=cfg.pathSpacingMm;
for figureIndex=1:numel(plan.figures)
    strokes=plan.figures(figureIndex).strokesXyz;
    tip=zeros(0,3); down=false(0,1);
    for k=1:numel(strokes)
        stroke=strokes{k};
        if k==1
            approach=linearSegment(stroke(1,:)+cfg.travelLiftMm*n,stroke(1,:),ds);
        else
            previous=strokes{k-1}(end,:);
            approach=[linearSegment(previous,previous+cfg.strokeLiftMm*n,ds); ...
                linearSegment(previous+cfg.strokeLiftMm*n,stroke(1,:)+cfg.strokeLiftMm*n,ds); ...
                linearSegment(stroke(1,:)+cfg.strokeLiftMm*n,stroke(1,:),ds)];


            approach=approach([true;vecnorm(diff(approach),2,2)>1e-9],:);
            approach=approach(2:end,:);
        end
        tip=[tip;approach(1:end-1,:);stroke];
        down=[down;false(size(approach,1)-1,1);true(size(stroke,1),1)];
    end
    lift=linearSegment(tip(end,:),tip(end,:)+cfg.travelLiftMm*n,ds);
    tip=[tip;lift(2:end,:)]; down=[down;false(size(lift,1)-1,1)];
    blocks(figureIndex)=struct('tip',tip,'penDown',down,'figure',figureIndex);
end
end

% Sample a straight path between two positions.
function points=linearSegment(first,last,spacing)
count=max(1,ceil(norm(last-first)/spacing));
fraction=(0:count).'/count; points=first+fraction.*(last-first);
end

% Attach the pen geometry to the Mirobot model used for planning.
function [robot,model]=bonus_build_robot(cfg)





addpath(fullfile(fileparts(fileparts(mfilename('fullpath'))),'Task1'));
[robot,~,model]=build_mirobot_mdh(67,"hardware");

model.jointLimitsDeg(4,:)=[-180 145];
model.jointLimits=deg2rad(model.jointLimitsDeg);
model.modelJointLimits(4,:)=model.jointLimits(4,:)+model.thetaOffsets(4);

model.modelToNativeSign=[1 -1 -1 1 -1 -1];
model.planningJointLimitsDeg=sort(model.jointLimitsDeg.*model.modelToNativeSign(:),2);

model.modelJointLimits(6,:)=model.thetaOffsets(6)+deg2rad([-1 1]*cfg.maxJ6Deg);
az=cfg.penAzimuthDeg;
ca=cosd(az); sa=sind(az);
offset=cfg.penOffsetMm*[ca;sa;0];
T=trvec2tform((offset+[0;0;cfg.penDropMm]).'/1000);
body=rigidBody('pen_tip'); joint=rigidBodyJoint('pen_fixed','fixed');
setFixedTransform(joint,T); body.Joint=joint; addBody(robot,body,'link6');
model.tcpName='pen_tip'; model.T6Pen=T;


a=corners([-25 25],[-25 25],[0 20]);
b=corners([-45 45],[-20 20],[15 50]);
c=corners([-12 12],[-35 35],[50 79]);
if cfg.gripperFitted
    model.gripperPointsMm=[a;b;c];
else

    az3=[ca -sa 0;sa ca 0;0 0 1];
    bar=corners([0 cfg.penOffsetMm+18],[-20 20],[0 20]);
    model.gripperPointsMm=[corners([-25 25],[-25 25],[0 10]);(az3*bar.').'];
end
end

% Generate the corner points of a box for clearance checks.
function p=corners(x,y,z)
[X,Y,Z]=ndgrid(x,y,z); p=[X(:) Y(:) Z(:)];
end

% Lay out the star and letters and map their strokes onto the board.
function [cfg,plan]=bonus_generate_paths(overrides)














arguments
    overrides struct = struct()
end

% Define the paper, board, tool, and drawing parameters.
cfg.paperSizeMm=[297 210];
cfg.boardTiltDeg=17;
cfg.boardLateralRiseMm=5;
cfg.boardLateralSpanMm=250;
cfg.boardWidthMm=300;
cfg.boardSlopeLengthMm=220;
cfg.boardThicknessMm=3;
cfg.tableZMm=0;
cfg.boardLowEdgeXMm=90;
cfg.penOffsetMm=30;
cfg.penDropMm=100;
cfg.penTailMm=40;
cfg.penAzimuthDeg=0;
cfg.gripperFitted=false;
cfg.planarJ5Deg=25;
cfg.jointMarginDeg=1.5;
cfg.maxJ6Deg=60;
cfg.penNormal=false;
cfg.maxPenTiltDeg=45;
cfg.travelLiftMm=20;
cfg.strokeLiftMm=7;
cfg.pathSpacingMm=1.0;
cfg.figureWidthMm=70.5;
cfg.letterHeightMm=71;








cfg.layout="packed";
cfg.rowVMm=20;
cfg.outerDropMm=0;
cfg.sheetMarginMm=4;
cfg.gridPitchMm=[120 88];
cfg.gridCentreVMm=0;
cfg.figurePitchMm=74;
cfg.innerRowVMm=30;
cfg.outerRowVMm=30;
cfg.real=struct('comPort',7,'drawFeed',600,'travelFeed',1500);
for name=string(fieldnames(overrides)).'
    cfg.(name)=overrides.(name);
end





assert(cfg.boardLowEdgeXMm>=82,'Bonus:Base', ...
    'The board would touch the robot base (80 mm radius in the scene model).');
flatU=[0 -1 0];
cfg.vAxis=[cosd(cfg.boardTiltDeg) 0 sind(cfg.boardTiltDeg)];
flatNormal=cross(flatU,cfg.vAxis);

roll=atan2d(cfg.boardLateralRiseMm*cosd(cfg.boardTiltDeg),cfg.boardLateralSpanMm);
cfg.uAxis=cosd(roll)*flatU-sind(roll)*flatNormal;
cfg.normal=cross(cfg.uAxis,cfg.vAxis);
cfg.normal=cfg.normal/norm(cfg.normal);
assert(cfg.normal(3)>0,'Bonus:Frame','Paper normal must point up, out of the paper.');
cfg.penAxis=-cfg.normal;

halfWidth=cfg.boardWidthMm/2;
cfg.boardLowEdgeCenterMm=[cfg.boardLowEdgeXMm 0 cfg.tableZMm]+halfWidth*(flatU-cfg.uAxis);
lowEdge=cfg.boardLowEdgeCenterMm+cfg.boardThicknessMm*cfg.normal;
cfg.boardCenterMm=lowEdge+cfg.paperSizeMm(2)/2*cfg.vAxis;

w=cfg.figureWidthMm; h=cfg.letterHeightMm; ds=cfg.pathSpacingMm;
names=["Six-point star","A","C","E"];



localStrokes={starPath(w,ds),letterA(w,h,ds),letterC(w,h,ds),letterE(w,h,ds)};
localPaths=cellfun(@(s) vertcat(s{:}),localStrokes,'UniformOutput',false);
% Choose the shape layout and place the strokes on the board.
switch cfg.layout
    case "grid"
        du=cfg.gridPitchMm(1)/2; dv=cfg.gridPitchMm(2)/2; vc=cfg.gridCentreVMm;
        centres=[-du vc+dv; du vc+dv; -du vc-dv; du vc-dv];
    case "row"
        pitch=cfg.figurePitchMm;
        centres=[-1.5*pitch cfg.outerRowVMm; -0.5*pitch cfg.innerRowVMm; ...
                  0.5*pitch cfg.innerRowVMm;  1.5*pitch cfg.outerRowVMm];
    case "packed"
        dv=[-1 0 0 -1]*cfg.outerDropMm;
        shifted=cellfun(@(p,d) p+[0 d],localPaths,num2cell(dv),'UniformOutput',false);
        [u,plan.strokeGapMm]=packRow(shifted, ...
            cfg.paperSizeMm(1)-2*cfg.sheetMarginMm);
        centres=[u(:) cfg.rowVMm+dv(:)];
end
figures=repmat(struct('name',"",'strokesUv',{{}},'strokesXyz',{{}}, ...
    'uv',[],'sizeMm',[]),1,4);
for index=1:4
    strokes=cellfun(@(s) s+centres(index,:),localStrokes{index},'UniformOutput',false);
    uv=vertcat(strokes{:});
    figures(index).name=names(index);
    figures(index).strokesUv=strokes;
    figures(index).strokesXyz=cellfun(@(s) boardToWorld(s,cfg),strokes,'UniformOutput',false);
    figures(index).uv=uv;
    figures(index).sizeMm=max(uv)-min(uv);
    assert(all(figures(index).sizeMm>=70-1e-9),'Bonus:FigureSize', ...
        '%s is only %.1f x %.1f mm; the task requires at least 70 x 70 mm.', ...
        names(index),figures(index).sizeMm);
end
allUv=vertcat(figures.uv);
assert(all(abs(allUv(:,1))<=cfg.paperSizeMm(1)/2-1) && ...
    all(abs(allUv(:,2))<=cfg.paperSizeMm(2)/2-1),'Bonus:Paper', ...
    'A figure leaves the A4 sheet.');

halfWidth=cfg.paperSizeMm(1)/2; halfHeight=cfg.paperSizeMm(2)/2;
plan.paperUv=[-halfWidth -halfHeight;halfWidth -halfHeight; ...
    halfWidth halfHeight;-halfWidth halfHeight;-halfWidth -halfHeight];
plan.paperXyz=boardToWorld(plan.paperUv,cfg);
plan.figures=figures;
plan.centresUv=centres;
end

% Fit the shapes within the usable board width.
function [centres,gap]=packRow(paths,usableWidth)



lo=0; hi=40;
for iteration=1:30
    gap=(lo+hi)/2;
    [centres,span]=placeWithGap(paths,gap);
    if span<=usableWidth, lo=gap; else, hi=gap; end
end
gap=lo; [centres,span]=placeWithGap(paths,gap);
centres=centres-(min(paths{1}(:,1))+centres(1))-span/2;
end

% Place the shapes in sequence at the requested spacing.
function [centres,span]=placeWithGap(paths,gap)
centres=zeros(1,numel(paths));
for k=2:numel(paths)
    centres(k)=centres(k-1)+closestOffset(paths{k-1},paths{k},gap);
end
span=(max(paths{end}(:,1))+centres(end))-(min(paths{1}(:,1))+centres(1));
end

% Find the required horizontal offset between adjacent shapes.
function offset=closestOffset(left,right,gap)



lo=0; hi=max(left(:,1))-min(right(:,1))+gap+1;
for iteration=1:30
    mid=(lo+hi)/2;
    shifted=right+[mid 0];
    d2=min(min((left(:,1)-shifted(:,1).').^2+(left(:,2)-shifted(:,2).').^2));
    if sqrt(d2)>=gap, hi=mid; else, lo=mid; end
end
offset=hi;
end

% Map coordinates on the paper plane to robot-base coordinates.
function xyz=boardToWorld(uv,cfg)
xyz=cfg.boardCenterMm+uv(:,1).*cfg.uAxis+uv(:,2).*cfg.vAxis;
end

% Sample the six-point star outline.
function strokes=starPath(width,spacing)


x=width/2; y=width/(2*sqrt(3));
upright=[x -y;-x -y;0 2*y;x -y];
inverted=[x y;-x y;0 -2*y;x y];
strokes={resamplePolyline(upright,spacing),resamplePolyline(inverted,spacing)};
end

% Generate the strokes for the letter A.
function strokes=letterA(width,height,spacing)


strokes={resamplePolyline([-width/2 -height/2;0 height/2;width/2 -height/2],spacing), ...
         resamplePolyline([-width/4 0;width/4 0],spacing)};
end

% Generate the stroke for the letter C.
function strokes=letterC(width,height,spacing)


gap=50;
a=width/(1+cosd(gap)); b=height/2;
cx=width/2-a*(1+cosd(gap))+a;
theta=deg2rad(linspace(gap,360-gap,2000)).';
dense=[cx+a*cos(theta) b*sin(theta)];
strokes={resamplePolyline(dense,spacing,true)};
end

% Generate the strokes for the letter E.
function strokes=letterE(width,height,spacing)


strokes={resamplePolyline([width/2 height/2;-width/2 height/2; ...
            -width/2 -height/2;width/2 -height/2],spacing), ...
         resamplePolyline([-width/2 0;width/2-6 0],spacing)};
end

% Resample a stroke at the requested point spacing.
function output=resamplePolyline(vertices,spacing,uniform)



if nargin>2 && uniform
    s=[0;cumsum(vecnorm(diff(vertices),2,2))];
    query=linspace(0,s(end),max(2,ceil(s(end)/spacing)+1)).';
    output=interp1(s,vertices,query,'linear');
    return
end
output=vertices(1,:);
for segment=1:size(vertices,1)-1
    delta=vertices(segment+1,:)-vertices(segment,:);
    count=max(1,ceil(norm(delta)/spacing));
    fraction=(1:count).'/count;
    output=[output;vertices(segment,:)+fraction.*delta];
end
end

% Plan drawing motions with the pen axis aligned to the paper normal.
function trajectory=bonus_plan_normal(robot,model,plan,cfg)

blocks=bonus_build_motion_path(plan,cfg);
axis=cfg.penAxis(:);
u=cfg.uAxis(:); v=cross(axis,u);
limits=model.planningJointLimitsDeg;
limits(2:3,:)=limits(2:3,:)+cfg.jointMarginDeg*[1 -1];
limits(6,:)=[-cfg.maxJ6Deg cfg.maxJ6Deg];
trajectory=struct('q',zeros(0,6),'tip',zeros(0,3),'penDown',false(0,1), ...
    'figureId',zeros(0,1),'tiltDeg',zeros(0,1));
previous=model.thetaOffsets;
for k=1:numel(blocks)
    b=blocks(k);
    [candidates,score]=blockCandidates(b.tip,axis,u,v,model,cfg,limits,previous);
    [~,order]=sort(score);
    found=false;
    for index=order
        q=candidates{index};
        if min(bonus_tool_clearance(robot,model,q,cfg))<10 || ...
            min(penForearmClearance(robot,model,q,cfg))<25,continue;end
        [travel,travelTip,ok]=raisedTransfer(robot,model,cfg,previous,q(1,:),k>1);
        if ~ok,continue;end
        found=true;
        break;
    end
    assert(found,'Bonus:NormalPath', ...
        '%s has no continuous paper-normal path with the required clearance.',plan.figures(k).name);
    tilt=zeros(size(q,1),1);
    for j=1:size(q,1)
        T=getTransform(robot,q(j,:),model.tcpName);
        tilt(j)=atan2d(norm(cross(T(1:3,3),axis)),dot(T(1:3,3),axis));
        assert(norm(1000*T(1:3,4).'-b.tip(j,:))<.01 && tilt(j)<.01, ...
            'Bonus:NormalFK','Paper-normal FK verification failed for %s.',plan.figures(k).name);
    end
    if k==1,travel=zeros(0,6);travelTip=zeros(0,3);end
    n=size(travel,1);
    trajectory.q=[trajectory.q;travel;q];
    trajectory.tip=[trajectory.tip;travelTip;b.tip];
    trajectory.penDown=[trajectory.penDown;false(n,1);b.penDown];
    trajectory.figureId=[trajectory.figureId;zeros(n,1);k*b.penDown];
    trajectory.tiltDeg=[trajectory.tiltDeg;nan(n,1);tilt];
    previous=q(end,:);
end
end

% Generate and score IK candidates for one drawing block.
function [candidates,score]=blockCandidates(tip,axis,u,v,model,cfg,limits,previous)
d=model.mdhMmDeg;
forearm=hypot(d(4,1),d(4,3));
bend=atan2d(d(4,3),d(4,1));
candidates={}; score=[];
for roll=-180:2:178
    x=cosd(roll)*u+sind(roll)*v;
    y=cross(axis,x);
    R=[x,y,axis];
    offset=cfg.penOffsetMm*(cosd(cfg.penAzimuthDeg)*x+sind(cfg.penAzimuthDeg)*y);
    wrist=tip-offset.'-(cfg.penDropMm+d(6,3))*axis.';
    q1=atan2d(wrist(:,2),wrist(:,1));
    dr=hypot(wrist(:,1),wrist(:,2))-d(2,1);
    dz=wrist(:,3)-d(1,3);
    cosElbow=(dr.^2+dz.^2-d(3,1)^2-forearm^2)/(2*d(3,1)*forearm);
    if any(abs(cosElbow)>1),continue;end
    for elbow=[-1 1]
        angle=elbow*acosd(cosElbow);
        q2=wrap(atan2d(dz,dr)-atan2d(forearm*sind(angle),d(3,1)+forearm*cosd(angle))-90);
        q3=wrap(angle+bend);

        a=q2+90+q3; c=cosd(q1); s=sind(q1);
        t=cosd(a); w=sind(a);
        M1=[c.*t,s.*t,w]*R;
        M2=([s,-c,zeros(size(c))]*R);
        M3=([c.*w,s.*w,-t]*R);
        for branch=[-1 1]
            q4=atan2d(branch*M2(:,3),branch*M1(:,3));
            q5=90+branch*acosd(max(-1,min(1,M3(:,3))));
            q6=atan2d(branch*M3(:,2),-branch*M3(:,1));
            angles=[q1 q2 q3 q4 q5 q6];
            margin=min([angles-limits(:,1).' limits(:,2).'-angles],[],'all');
            if margin<0||max(abs(diff(angles)),[],'all')>=4.9,continue;end
            q=deg2rad(angles)+model.thetaOffsets;
            candidates{end+1}=q;
            score(end+1)=max(abs(rad2deg(q(1,:)-previous)))+max(0,10-margin);
        end
    end
end
end

% Wrap an angle into the principal interval.
function angle=wrap(angle)
angle=mod(angle+180,360)-180;
end

% Find a raised transfer between drawing blocks.
function [q,tip,ok]=raisedTransfer(robot,model,cfg,from,to,allowHome)
routes={[from;to]};
if allowHome,routes{end+1}=[from;model.thetaOffsets;to];end
for route=routes
    nodes=route{1}; q=zeros(0,6);
    for k=1:size(nodes,1)-1
        steps=max(2,ceil(max(abs(rad2deg(nodes(k+1,:)-nodes(k,:))))));
        q=[q;nodes(k,:)+(0:steps-1).'/steps.*(nodes(k+1,:)-nodes(k,:))];
    end
    q=[q;to]; tip=zeros(size(q,1),3);
    for j=1:size(q,1)
        T=getTransform(robot,q(j,:),model.tcpName);
        tip(j,:)=1000*T(1:3,4).';
    end
    ok=all((tip-cfg.boardCenterMm)*cfg.normal.'>cfg.travelLiftMm/2) && ...
        min(bonus_tool_clearance(robot,model,q,cfg))>=10 && ...
        min(penForearmClearance(robot,model,q,cfg))>=25;
    if ok,q=q(2:end-1,:);tip=tip(2:end-1,:);return;end
end
end

% Estimate clearance between the pen and forearm.
function clearance=penForearmClearance(robot,model,q,cfg)


clearance=zeros(size(q,1),1);
u=linspace(0,1,31);
for j=1:size(q,1)
    P=getTransform(robot,q(j,:),model.tcpName);
    E=getTransform(robot,q(j,:),'link3');
    W=getTransform(robot,q(j,:),'link5');
    forearm=1000*(W(1:3,4)-E(1:3,4));
    rel=1000*(E(1:3,4)-P(1:3,4))+forearm*u;
    axis=-P(1:3,3);
    along=min(max(axis.'*rel,0),cfg.penDropMm+cfg.penTailMm);
    clearance(j)=min(vecnorm(rel-axis*along,2,1))-norm(forearm)/(2*(numel(u)-1));
end
end

% Plan drawing joints using the simplified planar model.
function trajectory=bonus_plan_planar(robot,model,plan,cfg)




assert(mod(cfg.penAzimuthDeg,360)==0,'Bonus:Planar', ...
    'The planar solution needs the holder in the arm plane (penAzimuthDeg=0).');
geo=linkGeometry(robot,model,cfg.planarJ5Deg);
blocks=bonus_build_motion_path(plan,cfg);
q=zeros(0,6); tip=zeros(0,3); down=false(0,1); id=zeros(0,1); tilt=zeros(0,1);
for k=1:numel(blocks)
    b=blocks(k); qb=solve(geo,model,b.tip,cfg,plan.figures(k).name);
    tb=zeros(size(qb,1),1); worst=0;
    for s=1:size(qb,1)
        T=getTransform(robot,qb(s,:),model.tcpName);
        worst=max(worst,norm(1000*T(1:3,4).'-b.tip(s,:)));
        tb(s)=acosd(max(-1,min(1,cfg.penAxis*T(1:3,3))));
    end
    assert(worst<.01,'Bonus:IK','%s: FK check failed by %.3f mm.',plan.figures(k).name,worst);
    assert(max(tb)<=cfg.maxPenTiltDeg,'Bonus:Tilt','%s needs %.1f deg of pen lean (limit %.0f).', ...
        plan.figures(k).name,max(tb),cfg.maxPenTiltDeg);
    if ~isempty(q)
        n=max(2,ceil(rad2deg(max(abs(qb(1,:)-q(end,:))))));
        f=(1:n-1).'/n; qt=q(end,:)+f.*(qb(1,:)-q(end,:)); tt=zeros(size(qt,1),3);
        for s=1:size(qt,1), T=getTransform(robot,qt(s,:),model.tcpName); tt(s,:)=1000*T(1:3,4).'; end
        h=min((tt-cfg.boardCenterMm)*cfg.normal.');
        assert(h>10,'Bonus:Travel','Pen-up travel dips to %.1f mm.',h);
        q=[q;qt]; tip=[tip;tt]; down=[down;false(n-1,1)]; id=[id;zeros(n-1,1)]; tilt=[tilt;nan(n-1,1)];
    end
    q=[q;qb]; tip=[tip;b.tip]; down=[down;b.penDown]; id=[id;k*b.penDown]; tilt=[tilt;tb];
    fprintf('  %-15s %4d samples, pen lean %4.1f-%4.1f deg\n',plan.figures(k).name,size(qb,1),min(tb),max(tb));
end
trajectory=struct('q',q,'tip',tip,'penDown',down,'figureId',id,'tiltDeg',tilt);
end

% Extract the link geometry used by the planar solver.
function g=linkGeometry(robot,model,q5)
[S,E,P]=points(robot,model,0,0,q5); [S1,E1]=points(robot,model,10,0,q5);
[~,E2,P2]=points(robot,model,0,10,q5); angle=@(v) atan2d(v(2),v(1));
g.q5=q5; g.S=S; g.L1=norm(E-S); g.L2=norm(P-E); g.aE=angle(E-S);
g.bend=wrapTo180(angle(P-E)-g.aE);
g.s2=sign(wrapTo180(angle(E1-S1)-g.aE)); g.s3=sign(wrapTo180(angle(P2-E2)-angle(P-E)));
end

% Read the reference points that define the planar linkage.
function [S,E,P]=points(robot,model,q2,q3,q5)
q=deg2rad([0 q2 q3 0 q5 0])+model.thetaOffsets;
f=@(name) getTransform(robot,q,name); s=f('link2'); e=f('link3'); p=f(model.tcpName);
S=1000*s([1 3],4).'; E=1000*e([1 3],4).'; P=1000*p([1 3],4).';
end

% Compute the joint solution for one planar drawing target.
function q=solve(g,model,tip,cfg,name)
d=[hypot(tip(:,1),tip(:,2))-g.S(1),tip(:,3)-g.S(2)];
c=(sum(d.^2,2)-g.L1^2-g.L2^2)/(2*g.L1*g.L2);
assert(all(abs(c)<=1),'Bonus:Reach','%s is out of reach.',name);
limits=model.planningJointLimitsDeg; m=cfg.jointMarginDeg; q=[];
for elbow=[-1 1]
    th=elbow*acosd(c); ph=atan2d(d(:,2),d(:,1))-atan2d(g.L2*sind(th),g.L1+g.L2*cosd(th));
    q2=g.s2*wrapTo180(ph-g.aE); q3=g.s3*wrapTo180(th-g.bend); n=numel(q2);
    candidate=[atan2d(tip(:,2),tip(:,1)) q2 q3 zeros(n,1) repmat(g.q5,n,1) zeros(n,1)];
    if all(q2>=limits(2,1)+m & q2<=limits(2,2)-m & q3>=limits(3,1)+m & q3<=limits(3,2)-m)
        q=candidate; break
    end
end
assert(~isempty(q),'Bonus:Limits','%s needs a joint beyond its limit.',name);
q=deg2rad(q)+model.thetaOffsets;
end

% Export simulated joint angles and smoothed speeds.
function bonus_plot_simulation_joints(actualPhysical,sampleTime,evidence)

[time,rows]=unique(sampleTime,'stable');
angles=rad2deg(unwrap(actualPhysical(rows,:),[],1));
smoothSeconds=0.75;
plotAngles=smoothdata(angles,1,'gaussian',smoothSeconds,'SamplePoints',time);
velocity=zeros(size(plotAngles));
for joint=1:6
    velocity(:,joint)=gradient(plotAngles(:,joint),time);
end

labels=compose('J%d',1:6);
data={plotAngles,velocity};
names=["Bonus simulated joint positions","Bonus simulated joint velocities"];
titles=["Angular Positions of All Six Robot Joints over Time", ...
        "Angular Velocities of All Six Robot Joints over Time"];
units=["Joint angle (deg)","Joint velocity (deg/s)"];
files=["bonus_coppeliasim_joint_positions.png","bonus_coppeliasim_joint_velocities.png"];
for k=1:2
    f=figure('Color','white','Name',names(k),'Position',[100 100 1100 680]);
    ax=axes(f);
    plot(ax,time,data{k},'LineWidth',1.3);
    grid(ax,'on'); box(ax,'on');
    xlabel(ax,'Time (s)'); ylabel(ax,units(k)); title(ax,titles(k));
    subtitle(ax,sprintf('Gaussian smoothing window: %.2f s',smoothSeconds));
    legend(ax,labels,'Location','eastoutside');
    exportgraphics(f,fullfile(evidence,files(k)),'Resolution',300);
end
end

% Estimate gripper height above the paper or table.
function height=bonus_tool_clearance(robot,model,q,cfg)



height=zeros(size(q,1),1);
for k=1:size(q,1)
    T=getTransform(robot,q(k,:),'link6');
    p=(T(1:3,1:3)*model.gripperPointsMm.'+1000*T(1:3,4)).';
    rel=p-cfg.boardCenterMm; s=rel*cfg.vAxis.'; t=rel*cfg.uAxis.';
    over=abs(t)<=cfg.boardWidthMm/2+10 & s>=-cfg.paperSizeMm(2)/2-10 & ...
        s<=cfg.boardSlopeLengthMm-cfg.paperSizeMm(2)/2+10;
    h=p(:,3)-cfg.tableZMm; plane=rel*cfg.normal.';
    h(over)=plane(over); height(k)=min(h);
end
end
