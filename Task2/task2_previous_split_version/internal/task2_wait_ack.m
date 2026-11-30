function feedback=task2_wait_ack(s,timeoutSeconds,index)
% Wait in the serial driver instead of polling with pause(0.001).
% A complete LF-terminated line is required; partial "o"/"k" is not an ACK.
oldTimeout=s.Timeout;
restore=onCleanup(@() setTimeout(s,oldTimeout)); %#ok<NASGU>
timer=tic; feedback="";
while toc(timer)<timeoutSeconds
    s.Timeout=max(0.001,timeoutSeconds-toc(timer));
    line=readline(s);
    if ismissing(line), break; end
    feedback=feedback+line+newline;
    if contains(line,'error','IgnoreCase',true)||contains(line,'alarm','IgnoreCase',true)
        error('Task2:ControllerError','Command %d rejected: %s',index,feedback);
    end
    if strcmpi(strtrim(line),'ok'), return; end
end
error('Task2:AckTimeout','No complete ok for command %d within %.2f s. Feedback: %s', ...
    index,timeoutSeconds,feedback);
end
function setTimeout(s,value)
try, s.Timeout=value; catch, end
end
