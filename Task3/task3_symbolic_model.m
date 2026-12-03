function symbolic=task3_symbolic_model()
% Derive symbolic forward kinematics and the joint Jacobian from MDH parameters.

syms q1 q2 q3 q4 q5 q6 real
q=[q1 q2 q3 q4 q5 q6]; model=task3_mdh_model();
T=sym(eye(4)); axes=sym(zeros(3,6));
% Compose the chain and record each joint axis in the base frame.
for joint=1:6
    theta=q(joint)+model.offset(joint);
    ca=cos(model.alpha(joint)); sa=sin(model.alpha(joint));
    ct=cos(theta); st=sin(theta);
    A=[ct -st 0 model.a(joint); ...
       st*ca ct*ca -sa -model.d(joint)*sa; ...
       st*sa ct*sa ca model.d(joint)*ca;0 0 0 1];
    fixed=T*[1 0 0 model.a(joint);0 ca -sa -model.d(joint)*sa; ...
        0 sa ca model.d(joint)*ca;0 0 0 1];
    axes(:,joint)=fixed(1:3,3);
    T=simplify(T*A);
end
% Store the pose and derive the linear and angular Jacobian blocks.
symbolic.q=q; symbolic.T06=T; symbolic.position=T(1:3,4);
symbolic.Jv=simplify(jacobian(symbolic.position,q));
symbolic.Jw=simplify(axes);
symbolic.J=[symbolic.Jv;symbolic.Jw];
end
