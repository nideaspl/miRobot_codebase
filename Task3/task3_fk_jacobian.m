function [T,J]=task3_fk_jacobian(q)
% Evaluate cached numeric forward kinematics and Jacobian functions.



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
