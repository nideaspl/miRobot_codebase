function [qModel,report,ok]=bonus_solve_path_ik(robot,model,positionsMm,penAxis,maxTiltDeg,qStart)
%BONUS_SOLVE_PATH_IK Pen-tip IK along a dense path with a tilt-cone pen constraint.
% positionsMm  N x 3 pen-tip positions in the Mirobot base frame (mm).
% penAxis      preferred pen direction (unit, holder -> tip), here the
%              inward paper normal.
% maxTiltDeg   largest allowed angle between the pen and penAxis.
% qStart       optional starting configuration (warm start for sample 1).
% qModel       N x 6 rigidBodyTree configurations (physical + mDH offset).
% ok           when requested, failure returns ok=false instead of erroring.
%
% Why a cone and not a fixed orientation: on the table-level 15-degree
% board the Mirobot cannot keep a 70 mm pen exactly normal to the paper
% over a full 80 mm figure. J2/J3 must fold the arm down so far that the
% pen would have to bend back to within 60 deg of the forearm, which J5
% ([-200,30] deg) does not allow. Letting a soft-tip pen lean by up to
% ~30 deg keeps the TIP exactly on the planned stroke (straight lines stay
% straight) while making the whole layout reachable.
%
% Each sample is solved with fmincon (SQP):
%   minimise   tilt^2 + w * |q - q_previous|^2
%   subject to tip(q) = target (equality), tilt <= maxTiltDeg,
%              physical joint limits (true bounds, no clamping).
% Warm-starting from the previous sample keeps the arm on one continuous
% branch; the first sample uses a multi-start search.
arguments
    robot
    model
    positionsMm (:,3) double
    penAxis (1,3) double
    maxTiltDeg (1,1) double = 30
    qStart double = []
end
penAxis=penAxis(:)/norm(penAxis); ok=true; report=struct();
lower=model.modelJointLimits(:,1).'; upper=model.modelJointLimits(:,2).';
options=optimoptions('fmincon','Algorithm','sqp','Display','off', ...
    'MaxIterations',200,'ConstraintTolerance',1e-4, ...
    'OptimalityTolerance',1e-6,'StepTolerance',1e-9, ...
    'SpecifyObjectiveGradient',true,'SpecifyConstraintGradient',true);
count=size(positionsMm,1); qModel=zeros(count,6);
positionError=zeros(count,1); tilt=zeros(count,1);
previous=qStart(:).';
for sample=1:count
    target=positionsMm(sample,:).'/1000;
    if isempty(previous)
        starts=initialGuesses(model,target,lower,upper);
        reference=[]; best=inf;
        for k=1:size(starts,1)
            [q,~,flag]=fmincon(@(q)cost(robot,model,q,penAxis,[],0), ...
                starts(k,:),[],[],[],[],lower,upper, ...
                @(q)constraints(robot,model,q,target,penAxis,maxTiltDeg),options);
            [e,a]=residual(robot,model,q,target,penAxis);
            if flag>0 && e<1e-4 && a<=maxTiltDeg+.1 && a<best
                best=a; qModel(sample,:)=q; reference=q;
            end
        end
        assert(~isempty(reference),'Bonus:IK', ...
            'No start configuration found for the first pen-tip sample.');
        q=reference;
    else
        weight=0.05;            % rad^2 tilt per rad^2 joint motion
        [q,~,flag]=fmincon(@(q)cost(robot,model,q,penAxis,previous,weight), ...
            previous,[],[],[],[],lower,upper, ...
            @(q)constraints(robot,model,q,target,penAxis,maxTiltDeg),options);
        [e,a]=residual(robot,model,q,target,penAxis);
        if nargout>2 && ~(flag>0 && e<2e-4 && a<=maxTiltDeg+.1)
            ok=false; qModel=qModel(1:sample-1,:); return
        end
        assert(flag>0 && e<2e-4 && a<=maxTiltDeg+.1,'Bonus:IK', ...
            ['No joint solution for pen-tip sample %d at [%.1f %.1f %.1f] mm ' ...
             '(residual %.2f mm, tilt %.1f deg). Move the board or the ' ...
             'figures into the reachable band.'],sample,positionsMm(sample,1), ...
            positionsMm(sample,2),positionsMm(sample,3),1000*e,a);
    end
    [positionError(sample),tilt(sample)]=residual(robot,model,q,target,penAxis);
    qModel(sample,:)=q; previous=q;
end
report.maxPositionErrorMm=1000*max(positionError);
report.tiltDeg=tilt;
report.maxTiltDeg=max(tilt);
report.maxJointStepDeg=rad2deg(max(abs(diff(qModel)),[],'all'));
end

function [f,g]=cost(robot,model,q,axis,previous,weight)
T=getTransform(robot,q,model.tcpName); z=T(1:3,3);
J=geometricJacobian(robot,q,model.tcpName);
c=max(-1,min(1,dot(z,axis))); angle=acos(c);
f=angle^2;
% d(angle)/dq = -1/sin(angle) * axis' * dz/dq,  dz/dq = omega x z
if angle>1e-6
    dz=-skew(z)*J(1:3,:);                 % columns: omega_i x z
    g=(2*angle*(-1/sin(angle))*(axis.'*dz)).';
else
    g=zeros(6,1);
end
if ~isempty(previous)
    d=q-previous; f=f+weight*(d*d.'); g=g+2*weight*d.';
end
end

function [c,ceq,gc,gceq]=constraints(robot,model,q,target,axis,maxTiltDeg)
T=getTransform(robot,q,model.tcpName); z=T(1:3,3);
J=geometricJacobian(robot,q,model.tcpName);
ceq=1000*(T(1:3,4)-target);              % mm, equality
gceq=1000*J(4:6,:).';
cosLimit=cosd(maxTiltDeg);
c=cosLimit-dot(z,axis);                  % tilt cone: z.axis >= cos(max)
gc=-(axis.'*(-skew(z)*J(1:3,:))).';
end

function S=skew(v)
S=[0 -v(3) v(2);v(3) 0 -v(1);-v(2) v(1) 0];
end

function [positionError,tilt]=residual(robot,model,q,target,axis)
T=getTransform(robot,q,model.tcpName);
positionError=norm(T(1:3,4)-target);
tilt=acosd(max(-1,min(1,dot(T(1:3,3),axis))));
end

function starts=initialGuesses(model,target,lower,upper)
% Physical-angle guesses for a folded-down arm reaching the table, both
% wrist roll branches, plus random configurations within the limits.
yaw=rad2deg(atan2(target(2),target(1)));
guess=[yaw 40 -60 0 -60 0; yaw 50 -80 180 -150 0; yaw 60 -100 0 -40 0; ...
       yaw 30 -40 180 -170 0; yaw 55 -60 0 -90 0; yaw 45 -90 -180 -160 0];
starts=deg2rad(guess)+model.thetaOffsets;
rng(7); random=lower+rand(14,6).*(upper-lower);
random(:,1)=deg2rad(yaw)+model.thetaOffsets(1);
starts=min(max([starts;random],lower),upper);
end
