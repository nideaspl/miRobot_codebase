function report = task2_check_serial()
% Read-only framing/latency test. Never sends homing or motion commands.
cfg=task2_config();
s=serialport(sprintf('COM%d',cfg.hardwareComPortNumber),115200,'Timeout',1);
cleanup=onCleanup(@() delete(s)); %#ok<NASGU>
report=struct();
for mode=1:2
    latency=nan(10,1); responses=strings(10,1);
    for k=1:10
        flush(s,'input'); timer=tic;
        if mode==1, write(s,'?','char');
        else, write(s,uint8(sprintf('?\r\n')),'uint8'); end
        buffer='';
        while toc(timer)<1
            n=s.NumBytesAvailable;
            if n>0, buffer=[buffer char(read(s,n,'uint8'))]; end %#ok<AGROW>
            if contains(buffer,'>'), latency(k)=toc(timer); break; end
            pause(0.001);
        end
        responses(k)=string(buffer);
        pause(0.1);
    end
    report(mode).latency=latency;
    report(mode).responses=responses;
    fprintf('Mode %d (1=raw ?, 2=CRLF): median %.4fs, max %.4fs, responses %d/10\n', ...
        mode,median(latency,'omitnan'),max(latency),sum(isfinite(latency)));
    disp(responses(end));
end
if ~isfolder(cfg.evidenceDir), mkdir(cfg.evidenceDir); end
save(fullfile(cfg.evidenceDir,'task2_serial_diagnostic.mat'),'report');
end
