function timing=task2_stream_commands(plan,cfg,sendFcn,ackFcn)
% Paced, acknowledged stream. FR5 reference: avoid catch-up bursts and keep
% slow work outside control. This does NOT turn G01 into a ServoJ interface.
% Injectable transport permits timing regression without accessing hardware.
n=numel(plan.indices);
timing=struct('sent',nan(n,1),'accepted',nan(n,1),'writeDuration',nan(n,1), ...
    'ackDuration',nan(n,1),'overrun',zeros(n,1),'completed',false);
timer=tic; deadline=0;
try
    for k=1:n
        % Coarse wait, then a short final spin; Windows pause is not realtime.
        while true
            left=deadline-toc(timer);
            if left<=0, break; end
            if left>0.004, pause(max(0,left-0.003)); end
        end
        timing.sent(k)=toc(timer);
        sendFcn(plan.commands{k});
        timing.writeDuration(k)=toc(timer)-timing.sent(k);
        ackStart=toc(timer);
        ackFcn(k);
        timing.accepted(k)=toc(timer);
        timing.ackDuration(k)=timing.accepted(k)-ackStart;
        % Each command describes the segment that starts at this send.
        % Never shorten the next interval to recover an earlier delay.
        target=timing.sent(k)+plan.duration(k);
        timing.overrun(k)=max(0,timing.accepted(k)-target);
        deadline=max(target,timing.accepted(k));
    end
    timing.completed=true;
catch err
    timing.errorIdentifier=err.identifier; timing.errorMessage=err.message;
    if ~isfolder(cfg.evidenceDir), mkdir(cfg.evidenceDir); end
    save(fullfile(cfg.evidenceDir,'task2_stream_failed.mat'),'timing','plan');
    rethrow(err);
end
end
