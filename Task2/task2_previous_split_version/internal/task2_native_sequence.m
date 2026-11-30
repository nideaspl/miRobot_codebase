function task2_native_sequence(s,cfg)
% Three full G01 joint moves: no host-generated interior micro-targets.
% Status values are controller estimates, not independently verified encoders.
stamp=char(datetime('now','Format','yyyyMMdd_HHmmss'));
base=fullfile(cfg.evidenceDir,['task2_native_' stamp]);
if ~isfolder(cfg.evidenceDir), mkdir(cfg.evidenceDir); end
record=zeros(0,8); raw=strings(0,1); boundaries=0; timer=tic;
try
    for k=2:4
        goal=cfg.qWaypointsDeg(k,:);
        cmd=task2_native_command(goal,cfg.hardwareNativeFeed);
        flush(s,'input');
        write(s,uint8(cmd),'uint8');
        stage=tic; nextQuery=0; buffer=''; confirmations=0; acknowledged=false;
        while toc(stage)<cfg.hardwareNativeTimeout
            if toc(stage)>=nextQuery
                write(s,'?','char'); nextQuery=toc(stage)+cfg.hardwareStatusPeriod;
            end
            n=s.NumBytesAvailable;
            if n>0
                buffer=[buffer char(read(s,n,'uint8'))]; %#ok<AGROW>
                if contains(lower(buffer),'error')||contains(lower(buffer),'alarm')
                    error('Task2:NativeController','Controller error: %s',buffer);
                end
                if ~isempty(regexp(buffer,'(?m)^\s*ok\s*\r?\n','once'))
                    acknowledged=true;
                end
                % Keep incomplete status frames across reads, consume complete ones.
                while contains(buffer,'>')
                    last=find(buffer=='>',1); frame=buffer(1:last); buffer=buffer(last+1:end);
                    [state,q]=task2_parse_status(frame);
                    if isempty(q), continue; end
                    record(end+1,:)=[toc(timer),k-1,q]; raw(end+1,1)=string(frame); %#ok<AGROW>
                    arrived=strcmpi(state,'Idle')&&all(abs(q-goal)<=cfg.hardwareArrivalToleranceDeg);
                    if arrived, confirmations=confirmations+1; else, confirmations=0; end
                end
                if numel(buffer)>8192, buffer=buffer(end-1023:end); end
            end
            if confirmations>=2&&acknowledged, break; end
            pause(0.005);
        end
        assert(confirmations>=2&&acknowledged,'Task2:NativeTimeout', ...
            'No confirmed arrival at waypoint %d. Inspect controller/connection.',k);
        boundaries(end+1)=toc(timer); %#ok<AGROW>
        fprintf('Arrived at %s: %s deg\n',cfg.waypointNames(k),mat2str(record(end,3:8),4));
    end
    completed=true; save([base '.mat'],'record','raw','boundaries','completed','cfg');
catch err
    completed=false; message=err.message;
    save([base '.mat'],'record','raw','boundaries','completed','message','cfg');
    rethrow(err);
end
writetable(array2table(record,'VariableNames', ...
    {'ReceivedTime_s','Segment','J1_deg','J2_deg','J3_deg','J4_deg','J5_deg','J6_deg'}),[base '.csv']);
assert(size(record,1)>=3,'Task2:NativeSamples','Not enough status samples to plot.');
r.time=record(:,1); r.q=deg2rad(record(:,3:8)); r.qd=zeros(size(r.q));
for j=1:6, r.qd(:,j)=gradient(r.q(:,j),r.time); end
r.tipPositions=task2_compute_tip_trajectory(r.q,cfg);
r.waypointTimes=boundaries; r.waypointNames=cfg.waypointNames;
r.waypointIndices=zeros(4,1);
for k=1:4, [~,r.waypointIndices(k)]=min(abs(r.time-boundaries(k))); end
r.positionSource="controller-reported angles; receive timestamps";
r.velocitySource="finite-difference estimate from status; NOT encoder speed";
task2_plot_results(r,cfg,string(['task2_native_' stamp]));
fprintf('Native comparison completed; status log saved to %s.csv\n',base);
end
