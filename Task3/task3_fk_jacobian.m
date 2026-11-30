function [T,J]=task3_fk_jacobian(q)
%TASK3_FK_JACOBIAN Numeric evaluation of the symbolic mDH expressions.
% The first call uses Symbolic Math Toolbox to derive and compile T06 and J.
% Later calls reuse the compiled functions during NR, simulation and hardware.
persistent forwardKinematics geometricJacobian
if isempty(forwardKinematics)
    symbolic=task3_symbolic_model();
    forwardKinematics=matlabFunction(symbolic.T06,'Vars',{symbolic.q});
    geometricJacobian=matlabFunction(symbolic.J,'Vars',{symbolic.q});
    fprintf('Symbolic FK/Jacobian preparation completed.\n');
end
q=reshape(q,1,6);
T=forwardKinematics(q);
J=geometricJacobian(q);
end
