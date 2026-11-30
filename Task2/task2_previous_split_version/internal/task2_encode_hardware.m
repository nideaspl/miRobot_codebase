function plan=task2_encode_hardware(trajectory,cfg)
% Prepare every byte before motion; no formatting or graphics in send loop.
% F conversion retains the existing dominant-axis deg/min assumption.
% Its exact timing must be calibrated for the installed firmware.
q=round(rad2deg(trajectory.q),4); t=trajectory.time;
keep=[true;any(diff(q)~=0,2)];
indices=find(keep); previous=indices(1:end-1); next=indices(2:end);
delta=max(abs(q(next,:)-q(previous,:)),[],2);
dt=t(next)-t(previous);
requested=60*delta./dt;
feed=round(max(cfg.hardwareMinJointFeedRate,requested),2);
assert(all(feed<=cfg.hardwareMaxJointFeedRate+0.005), ...
    'Task2:FeedLimit','Re-time the trajectory: feed exceeds cap.');
assert(all(delta<=cfg.hardwareMaxCommandStepDeg+0.0001), ...
    'Task2:StepLimit','Rounded command step exceeds cap.');
commands=cell(numel(next),1);
for k=1:numel(next)
    commands{k}=uint8(sprintf(['M21G90 G01 X%.4fY%.4fZ%.4fA%.4fB%.4fC%.4f' ...
        'F%.2f\r\n'],q(next(k),:),feed(k)));
end
plan=struct('indices',next,'commands',{commands},'feed',feed, ...
    'roundedQDeg',q,'requestedFeed',requested,'duration',dt);
end
