function run_task2(mode)
%TASK2 Single project entry. Default: preview only, no hardware connection.
% run_task2('robot') native three-segment diagnostic; 'stream' = old stream.
if nargin==0, mode="preview"; end
root=fileparts(mfilename('fullpath'));
addpath(root,fullfile(root,'internal'));
switch lower(string(mode))
    case "preview"
        task2_prepare_mirobot;
    case "robot"
        task2_run_mirobot_impl("native");
    case "stream"
        task2_run_mirobot_impl("stream");
    case "sim"
        jar=fullfile(root,'lib','jeromq-0.5.2.jar');
        if ~any(strcmp(javaclasspath('-all'),jar)), javaaddpath(jar); end
        task2_run_coppeliasim_impl;
    case "offline"
        task2_run_offline;
    case "check"
        task2_test_hardware_plan; task2_test_stream; task2_test_native;
        fprintf('Offline checks passed. No robot connection was opened.\n');
    case "serial"
        task2_check_serial;
    case "replot"
        task2_replot_mirobot_log;
    otherwise
        error('Task2:Mode','Use preview, robot, stream, sim, offline, check, serial or replot.');
end
end
