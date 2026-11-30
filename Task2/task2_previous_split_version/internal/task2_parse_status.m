function [state,q]=task2_parse_status(text)
% Official Angle(ABCDXYZ) layout -> physical joint order XYZABC (exclude D).
state=""; q=[];
tokens=regexp(char(text),'<([^,>]+),Angle\(ABCDXYZ\):([^,>]+),([^,>]+),([^,>]+),([^,>]+),([^,>]+),([^,>]+),([^,>]+),','tokens');
if isempty(tokens), return; end
t=tokens{end}; a=str2double(t(2:8));
if any(~isfinite(a)), return; end
state=string(t{1}); q=a([5 6 7 1 2 3]);
end
