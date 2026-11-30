function model=task3_mdh_model()
%TASK3_MDH_MODEL Modified-DH parameters from the Task I Mirobot model.
table=[0 0 127 0;29.69 -90 0 -90;108 0 0 0;20 -90 168.98 180; ...
    0 -90 0 -90;0 90 24.29 0];
model.a=table(:,1)/1000;
model.alpha=deg2rad(table(:,2));
model.d=table(:,3)/1000;
model.offset=deg2rad(table(:,4));
end
