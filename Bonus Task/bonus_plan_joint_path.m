function trajectory=bonus_plan_joint_path(robot,model,plan,cfg)
%BONUS_PLAN_JOINT_PATH Complete joint trajectory for all four figures.
% For every figure block (descend - stroke - lift) the first configuration
% is found by a multi-start search; each distinct start is then tracked
% sample by sample with bonus_solve_path_ik, and the run with the smallest
% pen tilt is kept. This avoids being trapped on a wrist branch that runs
% into J5's limit halfway through a letter. Between figures the pen is
% cfg.travelLiftMm above the paper and the arm moves in joint space; the
% intermediate pen-tip positions are checked to stay clear of the paper.
%
% Output fields (N samples):
%   q        N x 6 rigidBodyTree configurations (physical + mDH offset)
%   tip      N x 3 commanded pen tip (mm, base frame; FK for travel moves)
%   penDown  N x 1 logical
%   figureId N x 1 (0 while travelling)
%   tiltDeg  N x 1 pen angle from the paper normal
blocks=bonus_build_motion_path(plan,cfg);
q=zeros(0,6); tip=zeros(0,3); penDown=false(0,1); figureId=zeros(0,1); tilt=zeros(0,1);
for k=1:numel(blocks)
    block=blocks(k);
    starts=distinctStarts(robot,model,block.tip(1,:),cfg);
    best=[]; bestTilt=inf;
    for s=1:size(starts,1)
        [qBlock,report,ok]=bonus_solve_path_ik(robot,model,block.tip, ...
            cfg.penAxis,cfg.maxPenTiltDeg,starts(s,:));
        if ok && report.maxTiltDeg<bestTilt
            best=qBlock; bestTilt=report.maxTiltDeg; bestReport=report;
        end
    end
    assert(~isempty(best),'Bonus:IK', ...
        ['%s cannot be drawn within a %.0f-degree pen tilt. Move the ' ...
         'board/figures or lengthen the pen (cfg.penLengthMm).'], ...
        plan.figures(k).name,cfg.maxPenTiltDeg);
    fprintf('  %-15s %4d samples, pen tilt %4.1f-%4.1f deg\n',plan.figures(k).name, ...
        size(best,1),min(bestReport.tiltDeg),bestTilt);
    if ~isempty(q)
        [qTravel,tipTravel]=jointTravel(robot,model,q(end,:),best(1,:),cfg);
        q=[q;qTravel]; tip=[tip;tipTravel]; %#ok<AGROW>
        penDown=[penDown;false(size(qTravel,1),1)]; figureId=[figureId;zeros(size(qTravel,1),1)]; %#ok<AGROW>
        tilt=[tilt;nan(size(qTravel,1),1)]; %#ok<AGROW>
    end
    q=[q;best]; tip=[tip;block.tip]; penDown=[penDown;block.penDown]; %#ok<AGROW>
    figureId=[figureId;block.figure*block.penDown]; tilt=[tilt;bestReport.tiltDeg]; %#ok<AGROW>
end
trajectory=struct('q',q,'tip',tip,'penDown',penDown,'figureId',figureId,'tiltDeg',tilt);
end

function starts=distinctStarts(robot,model,tipMm,cfg)
% Multi-start IK for one point; keep up to four clearly different
% solutions (>15 deg apart in some joint), lowest tilt first.
target=tipMm(:)/1000; axis=cfg.penAxis(:);
lower=model.modelJointLimits(:,1).'; upper=model.modelJointLimits(:,2).';
yaw=atan2(target(2),target(1));
guess=deg2rad([0 40 -60 0 -60 0;0 50 -80 180 -150 0;0 20 -30 0 -70 0; ...
    0 60 -100 0 -40 0;0 10 -10 180 -170 0;0 0 -20 0 -80 0; ...
    0 -20 0 0 -90 0;0 30 -50 180 -160 0])+model.thetaOffsets;
guess(:,1)=yaw+model.thetaOffsets(1);
options=optimoptions('fmincon','Algorithm','sqp','Display','off', ...
    'MaxIterations',200,'SpecifyObjectiveGradient',true, ...
    'SpecifyConstraintGradient',true);
found=zeros(0,6); tilts=zeros(0,1);
for k=1:size(guess,1)
    [qk,~,flag]=fmincon(@(q)tiltCost(robot,model,q,axis),min(max(guess(k,:),lower),upper), ...
        [],[],[],[],lower,upper,@(q)positionConstraint(robot,model,q,target),options);
    T=getTransform(robot,qk,model.tcpName);
    if flag<=0 || norm(T(1:3,4)-target)>1e-4, continue; end
    a=acosd(max(-1,min(1,T(1:3,3).'*axis)));
    if a>cfg.maxPenTiltDeg, continue; end
    if isempty(found) || all(max(abs(found-qk),[],2)>deg2rad(15))
        found(end+1,:)=qk; tilts(end+1,1)=a; %#ok<AGROW>
    end
end
[~,order]=sort(tilts); starts=found(order(1:min(4,end)),:);
end

function [qTravel,tipTravel]=jointTravel(robot,model,qFrom,qTo,cfg)
% Joint-space move between figures (pen up), <= 1 deg per sample. The
% pen tip must stay at least half the lift height above the paper.
steps=max(2,ceil(rad2deg(max(abs(qTo-qFrom)))/1.0));
fraction=(1:steps-1).'/steps;
qTravel=qFrom+fraction.*(qTo-qFrom);
tipTravel=zeros(size(qTravel,1),3);
for k=1:size(qTravel,1)
    T=getTransform(robot,qTravel(k,:),model.tcpName); tipTravel(k,:)=1000*T(1:3,4).';
end
height=(tipTravel-cfg.boardCenterMm)*cfg.normal.';
assert(isempty(height) || min(height)>cfg.travelLiftMm/2,'Bonus:Travel', ...
    'Pen-up travel between figures dips to %.1f mm above the paper.',min(height));
end

function [f,g]=tiltCost(robot,model,q,axis)
T=getTransform(robot,q,model.tcpName); z=T(1:3,3);
J=geometricJacobian(robot,q,model.tcpName);
f=-(z.'*axis); g=-(axis.'*(-skew(z)*J(1:3,:))).';
end

function [c,ceq,gc,gceq]=positionConstraint(robot,model,q,target)
T=getTransform(robot,q,model.tcpName); J=geometricJacobian(robot,q,model.tcpName);
c=[]; gc=[]; ceq=1000*(T(1:3,4)-target); gceq=1000*J(4:6,:).';
end

function S=skew(v)
S=[0 -v(3) v(2);v(3) 0 -v(1);-v(2) v(1) 0];
end
