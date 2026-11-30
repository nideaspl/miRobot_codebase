function task2_test_native()
[state,q]=task2_parse_status('<Idle,Angle(ABCDXYZ):4,5,6,999,1,2,3,Cartesian coordinate');
assert(state=="Idle"&&isequal(q,[1 2 3 4 5 6]));
[~,q]=task2_parse_status('<Idle,Angle(ABCDXYZ):4,5,'); assert(isempty(q));
c=task2_config();
for k=2:4
    cmd=task2_native_command(c.qWaypointsDeg(k,:),c.hardwareNativeFeed);
    assert(endsWith(cmd,sprintf('\r\n')));
    assert(count(string(cmd),'G01')==1);
end
assert(isfolder(c.task1Dir)&&isfolder(c.task2Dir));
assert(isfile(fullfile(c.task2Dir,'lib','jeromq-0.5.2.jar')));
fprintf('PASS: native command formatting, ABCDXYZ mapping, relocated dependencies.\n');
end
