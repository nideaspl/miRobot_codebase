function model = task2_mdh_model()
% Define the self-contained Task 2 MDH model and its forward kinematics.
table = [ ...
      0.00,   0, 127.00,   0;
     29.69,  90,   0.00,  90;
    108.00,   0,   0.00,   0;
     20.00,  90, 168.98,   0;
      0.00, -90,   0.00, -90;
      0.00,  90,  24.29,   0];
model.a = table(:,1) / 1000;
model.alpha = deg2rad(table(:,2));
model.d = table(:,3) / 1000;
model.offset = deg2rad(table(:,4));
mdh = [model.a, model.alpha, model.d, model.offset];
model.forwardKinematics = @(q) frame6Transform(q, mdh);
end

% Compose the six MDH transforms to obtain the flange pose.
function T = frame6Transform(q, mdh)
q = reshape(q,1,6);
T = eye(4);
for i = 1:6
    a = mdh(i,1);
    ca = cos(mdh(i,2));
    sa = sin(mdh(i,2));
    d = mdh(i,3);
    theta = q(i) + mdh(i,4);
    ct = cos(theta);
    st = sin(theta);
    T = T * [ct,    -st,     0,       a; ...
             st*ca,  ct*ca, -sa, -d*sa; ...
             st*sa,  ct*sa,  ca,  d*ca; ...
             0,      0,      0,       1];
end
end
