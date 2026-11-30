function [cfg,plan]=bonus_generate_paths(overrides)
%BONUS_GENERATE_PATHS Group B drawing plan on the 15-degree inclined board.
%
% Board model (taken from the Bonus Task VI photographs):
%   * a 300 mm wide board, its LOW edge resting on the table on the robot
%     side, rising AWAY from the robot at 15 deg and held up by two legs;
%   * a landscape A4 sheet (297 x 210 mm) taped to it, its 297 mm side
%     along the low edge and centred on the robot X axis (Y = 0).
%
% Frames (all in the Mirobot base frame, mm; Z = 0 is the table top):
%   u  = across the sheet, reader's right (base -Y)
%   v  = up the slope, away from the robot = [cos15 0 sin15]
%   n  = paper normal = u x v, pointing up and back toward the robot
% The preferred pen direction is normal to the paper (pen axis = -n). The
% IK lets the soft-tip pen lean up to cfg.maxPenTiltDeg from it; with the
% nominal 120 mm pen the actual lean stays around 11 deg or less.
%
% Pen length matters most. J5 ([-200,30] deg) cannot bend the pen back to
% within 60 deg of the forearm, so with a short pen (70 mm) the arm has to
% fold down so far to reach this table-level board that the pen leans
% 30-60 deg and the centre of the sheet becomes unreachable. Clamping the
% pen so that its tip is ~120 mm from the flange keeps the arm higher and
% the pen within ~11 deg of the paper normal over all four figures.
% See README_Bonus.md for the reachability analysis.
arguments
    overrides struct = struct()
end

cfg.paperSizeMm=[297 210];
cfg.boardTiltDeg=15;
cfg.boardWidthMm=300;
cfg.boardSlopeLengthMm=220;     % board length along the slope
cfg.boardThicknessMm=3;
cfg.tableZMm=0;                 % table top in the Mirobot base frame
cfg.boardLowEdgeXMm=70;         % base axis -> low edge of board/paper (MEASURE)
cfg.penLengthMm=120;            % flange -> pen tip along tool Z (SET + MEASURE)
cfg.maxPenTiltDeg=30;           % allowed lean of the soft-tip pen from the normal
cfg.travelLiftMm=25;            % pen-up height above the paper between figures
cfg.strokeLiftMm=8;             % pen-up height between strokes of one figure
cfg.pathSpacingMm=1.0;          % sample spacing along every stroke
cfg.figureWidthMm=70.5;         % >= 70 mm (task: no less than 7 x 7 cm)
cfg.letterHeightMm=78;
% Layout. The reachable part of the board is a strip only ~110-130 mm deep
% (radially from the base), so the figures must stay in one row; a 2 x 2
% grid fails for every board position tested (55-130 mm). Four >= 70 mm
% figures leave only ~17 mm spare on the 297 mm sheet, so:
%   "packed" (default) spaces neighbours by the true distance between
%            their STROKES, not their bounding boxes. The star's side
%            points, A's sloping legs and C's round back nest into each
%            other's empty corners, and every neighbour pair gets the same,
%            largest possible stroke-to-stroke gap (C-E included).
%   "row"    equal 74 mm pitch between bounding boxes (~3 mm gaps).
%   "grid"   2 x 2, kept for reference (not reachable).
cfg.layout="packed";
cfg.rowVMm=30;                  % packed: v of the row centre line
cfg.sheetMarginMm=4;            % packed: clearance to the sheet edges
cfg.gridPitchMm=[120 88];       % grid: column and row spacing
cfg.gridCentreVMm=0;            % grid: v of the grid centre
cfg.figurePitchMm=74;           % row: centre-to-centre across the sheet
cfg.innerRowVMm=30;             % row: v of the two inner figure centres
cfg.outerRowVMm=30;             % row: v of the two outer figure centres
cfg.real=struct('comPort',7,'drawFeed',600,'travelFeed',1500, ...
    'boardCalibrated',false,'penLengthCalibrated',false);
for name=string(fieldnames(overrides)).'
    cfg.(name)=overrides.(name);
end

% Reading frame of the sheet, as seen by a person behind the robot looking
% at the board (which faces the robot): v = "up" = up the slope, u =
% "right" = base -Y. (u, v, n) must be right-handed, otherwise every
% figure is drawn as its mirror image.
cfg.uAxis=[0 -1 0];
cfg.vAxis=[cosd(cfg.boardTiltDeg) 0 sind(cfg.boardTiltDeg)];
cfg.normal=cross(cfg.uAxis,cfg.vAxis);          % = [-sin15 0 cos15]
cfg.normal=cfg.normal/norm(cfg.normal);
assert(cfg.normal(3)>0,'Bonus:Frame','Paper normal must point up, out of the paper.');
cfg.penAxis=-cfg.normal;                        % pen points into the paper
lowEdge=[cfg.boardLowEdgeXMm 0 cfg.tableZMm]+cfg.boardThicknessMm*cfg.normal;
cfg.boardCenterMm=lowEdge+cfg.paperSizeMm(2)/2*cfg.vAxis;   % paper centre

w=cfg.figureWidthMm; h=cfg.letterHeightMm; ds=cfg.pathSpacingMm;
names=["Six-point star","A","C","E"];
% Each figure is a list of strokes (pen down from start to end of each).
% No line is ever drawn twice: the star is one Euler circuit that covers
% every edge exactly once, A and E use a short pen lift instead of
% retracing, and C is a single arc.
localStrokes={starPath(w,ds),letterA(w,h,ds),letterC(w,h,ds),letterE(w,h,ds)};
localPaths=cellfun(@(s) vertcat(s{:}),localStrokes,'UniformOutput',false);
switch cfg.layout
    case "grid"
        du=cfg.gridPitchMm(1)/2; dv=cfg.gridPitchMm(2)/2; vc=cfg.gridCentreVMm;
        centres=[-du vc+dv; du vc+dv; -du vc-dv; du vc-dv];
    case "row"
        pitch=cfg.figurePitchMm;
        centres=[-1.5*pitch cfg.outerRowVMm; -0.5*pitch cfg.innerRowVMm; ...
                  0.5*pitch cfg.innerRowVMm;  1.5*pitch cfg.outerRowVMm];
    case "packed"
        [u,plan.strokeGapMm]=packRow(localPaths, ...
            cfg.paperSizeMm(1)-2*cfg.sheetMarginMm);
        centres=[u(:) repmat(cfg.rowVMm,4,1)];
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

function [centres,gap]=packRow(paths,usableWidth)
% Place the figures left to right so that every pair of neighbours has
% the same minimum stroke-to-stroke distance (gap), as large as the
% usable sheet width allows. Returns the u of each figure centre.
lo=0; hi=40;
for iteration=1:30
    gap=(lo+hi)/2;
    [centres,span]=placeWithGap(paths,gap);
    if span<=usableWidth, lo=gap; else, hi=gap; end
end
gap=lo; [centres,span]=placeWithGap(paths,gap);
centres=centres-(min(paths{1}(:,1))+centres(1))-span/2;   % centre the row
end

function [centres,span]=placeWithGap(paths,gap)
centres=zeros(1,numel(paths));
for k=2:numel(paths)
    centres(k)=centres(k-1)+closestOffset(paths{k-1},paths{k},gap);
end
span=(max(paths{end}(:,1))+centres(end))-(min(paths{1}(:,1))+centres(1));
end

function offset=closestOffset(left,right,gap)
% Smallest horizontal offset of `right` relative to `left` for which no
% point of the two strokes is closer than `gap` (strokes are densely
% sampled, so point distances approximate segment distances to ~0.5 mm).
lo=0; hi=max(left(:,1))-min(right(:,1))+gap+1;
for iteration=1:30
    mid=(lo+hi)/2;
    shifted=right+[mid 0];
    d2=min(min((left(:,1)-shifted(:,1).').^2+(left(:,2)-shifted(:,2).').^2));
    if sqrt(d2)>=gap, hi=mid; else, lo=mid; end
end
offset=hi;
end

function xyz=boardToWorld(uv,cfg)
xyz=cfg.boardCenterMm+uv(:,1).*cfg.uAxis+uv(:,2).*cfg.vAxis;
end

function strokes=starPath(width,spacing)
% Regular hexagram (two equilateral triangles). Width w gives height
% 2w/sqrt(3). The Euler circuit below covers every one of the 18 edge
% segments exactly once (no retracing), so the star is one stroke.
w=width; h=2*w/sqrt(3);
nodes=[0 h/2;-w/2 h/4;w/2 h/4;-w/2 -h/4;w/2 -h/4;0 -h/2; ...
    -w/6 h/4;w/6 h/4;-w/3 0;w/3 0;-w/6 -h/4;w/6 -h/4];
T=1; TL=2; TR=3; BL=4; BR=5; B=6; a=7; b=8; c=9; d=10; e=11; f=12;
edges=[T a;a c;c BL;BL e;e f;f BR;BR d;d b;b T; ...
       B e;e c;c TL;TL a;a b;b TR;TR d;d f;f B];
unused=true(size(edges,1),1); stack=T; circuit=[];
while ~isempty(stack)
    vertex=stack(end);
    edge=find(unused & (edges(:,1)==vertex|edges(:,2)==vertex),1);
    if isempty(edge)
        circuit(end+1)=vertex; stack(end)=[]; %#ok<AGROW>
    else
        unused(edge)=false;
        if edges(edge,1)==vertex, next=edges(edge,2); else, next=edges(edge,1); end
        stack(end+1)=next; %#ok<AGROW>
    end
end
strokes={resamplePolyline(nodes(fliplr(circuit),:),spacing)};
end

function strokes=letterA(width,height,spacing)
% Stroke 1: left leg up, right leg down. Stroke 2: crossbar (pen lifted
% in between, so no part of a leg is drawn twice).
strokes={resamplePolyline([-width/2 -height/2;0 height/2;width/2 -height/2],spacing), ...
         resamplePolyline([-width/4 0;width/4 0],spacing)};
end

function strokes=letterC(width,height,spacing)
% Elliptical arc (one smooth curve, continuous tangent everywhere) with
% its opening on the right, as in the sans-serif C of the task sheet.
gap=50;                                    % half-angle of the opening (deg)
a=width/(1+cosd(gap)); b=height/2;         % bounding width = a(1+cos gap)
cx=width/2-a*(1+cosd(gap))+a;              % centre the bounding box on 0
theta=deg2rad(linspace(gap,360-gap,2000)).';
dense=[cx+a*cos(theta) b*sin(theta)];
strokes={resamplePolyline(dense,spacing,true)};
end

function strokes=letterE(width,height,spacing)
% Stroke 1: top bar right->left, spine down, bottom bar left->right.
% Stroke 2: middle bar, starting on the spine (pen lifted in between).
strokes={resamplePolyline([width/2 height/2;-width/2 height/2; ...
            -width/2 -height/2;width/2 -height/2],spacing), ...
         resamplePolyline([-width/2 0;width/2-6 0],spacing)};
end

function output=resamplePolyline(vertices,spacing,uniform)
% Straight segments are sampled exactly on the line between vertices, so
% straight strokes stay straight; with uniform=true a dense curve is
% re-sampled at equal arc length instead.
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
    output=[output;vertices(segment,:)+fraction.*delta]; %#ok<AGROW>
end
end
