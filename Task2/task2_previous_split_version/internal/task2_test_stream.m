function task2_test_stream()
% Mock transport: validate late acknowledgement handling without a robot.
c=task2_config();
p.indices=(1:6).'; p.commands=num2cell(uint8(1:6));
p.duration=0.02*ones(6,1);
sent=uint8([]);
t=task2_stream_commands(p,c,@send,@ack);
assert(isequal(sent,uint8(1:6)),'Missing/reordered command');
assert(all(diff(t.sent)>=p.duration(1:end-1)-1e-4),'Catch-up burst detected');
assert(t.overrun(3)>0.03,'Injected stall was not recorded');
assert(all(t.sent(2:end)>=t.accepted(1:end-1)),'Sent before acknowledgement');
fprintf('PASS: stream ordering, acknowledgement flow control, no catch-up after injected 80 ms stall.\n');
    function send(bytes)
        sent(end+1)=bytes;
    end
    function ack(k)
        if k==3, pause(0.08); end
    end
end
