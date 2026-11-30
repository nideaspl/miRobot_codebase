function blocks=bonus_build_motion_path(plan,cfg)
%BONUS_BUILD_MOTION_PATH Cartesian pen-tip blocks (mm, base frame), one per figure.
% Each block starts cfg.travelLiftMm above the first stroke, descends
% along the paper normal and draws the figure's strokes in order. Between
% strokes of the same figure the pen lifts cfg.strokeLiftMm, moves in a
% straight line parallel to the paper and descends again, so no line is
% ever drawn twice. The block ends cfg.travelLiftMm above the last stroke.
% Moves between blocks are planned in joint space (bonus_plan_joint_path).
%   blocks(k).tip      M x 3 pen-tip positions
%   blocks(k).penDown  M x 1 logical, true while the pen touches the paper
%   blocks(k).figure   figure index k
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
            approach=unique(approach,'rows','stable');
            approach=approach(2:end,:);      % first point = end of last stroke
        end
        tip=[tip;approach(1:end-1,:);stroke]; %#ok<AGROW>
        down=[down;false(size(approach,1)-1,1);true(size(stroke,1),1)]; %#ok<AGROW>
    end
    lift=linearSegment(tip(end,:),tip(end,:)+cfg.travelLiftMm*n,ds);
    tip=[tip;lift(2:end,:)]; down=[down;false(size(lift,1)-1,1)];
    blocks(figureIndex)=struct('tip',tip,'penDown',down,'figure',figureIndex);
end
end

function points=linearSegment(first,last,spacing)
count=max(1,ceil(norm(last-first)/spacing));
fraction=(0:count).'/count; points=first+fraction.*(last-first);
end
