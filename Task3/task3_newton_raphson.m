function [q,info]=task3_newton_raphson(position,rotation,q0,cfg)
% Solve a Cartesian tool pose iteratively and report convergence.

q=q0(:).'; converged=false;
% Iterate on position and tool-axis errors using a damped Jacobian update.
for iteration=1:cfg.maxIterations
    [T,J]=task3_fk_jacobian(q); toolAxis=T(1:3,3);
    positionError=position(:)-T(1:3,4);
    orientationError=cross(toolAxis,rotation(:,3));
    orientationJacobian=(eye(3)-toolAxis*toolAxis.')*J(4:6,:);
    activeJacobian=[J(1:3,:);orientationJacobian];
    error=[positionError;orientationError];
    if norm(positionError)<cfg.positionTolerance && ...
            norm(orientationError)<cfg.orientationTolerance
        converged=true; break
    end
    step=activeJacobian'/(activeJacobian*activeJacobian'+cfg.damping^2*eye(6))*error;
    if norm(step)>cfg.maxStep, step=step*cfg.maxStep/norm(step); end
    q=q+step.';
    q=min(max(q,cfg.jointLimits(:,1).'),cfg.jointLimits(:,2).');
end
info=struct('converged',converged,'iterations',iteration, ...
    'positionError',norm(positionError),'orientationError',norm(orientationError));
end
