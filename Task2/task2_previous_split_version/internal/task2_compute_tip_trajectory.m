function tipPositions = task2_compute_tip_trajectory(qPhysical,cfg)
%TASK2_COMPUTE_TIP_TRAJECTORY Calculate the frame-6 path from the Task I model.

arguments
    qPhysical (:,6) double
    cfg (1,1) struct = task2_config()
end

assert(isfolder(cfg.task1Dir),'Task2:MissingTask1', ...
    'Task I folder was not found: %s',cfg.task1Dir);
addpath(cfg.task1Dir);
[robotNoEE,~,model] = build_mirobot_mdh(0,"drawn_physical_v2");

tipPositions = zeros(size(qPhysical,1),3);
for sampleIndex = 1:size(qPhysical,1)
    % drawn_physical_v2 defines q1...q6 in the physical Mirobot positive
    % directions. Keep the assessed/controller angles unchanged and add
    % only the fixed theta offsets stated in the mDH table.
    qModel = qPhysical(sampleIndex,:)+model.thetaOffsets;
    transform = getTransform(robotNoEE,qModel,model.frame6Name);
    tipPositions(sampleIndex,:) = transform(1:3,4).';
end
end
