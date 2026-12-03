function model=task3_mdh_model()
% Define the MDH dimensions and joint offsets used by Task 3.

table=[0 0 127 0;29.69 -90 0 -90;108 0 0 0;20 -90 168.98 180; ...
    0 -90 0 -90;0 90 24.29 0];
model.a=table(:,1)/1000;
model.alpha=deg2rad(table(:,2));
model.d=table(:,3)/1000;
model.offset=deg2rad(table(:,4));
end
