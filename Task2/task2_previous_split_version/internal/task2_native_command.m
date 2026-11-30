function cmd=task2_native_command(q,feed)
assert(isrow(q)&&numel(q)==6&&all(isfinite(q))&&isscalar(feed)&&isfinite(feed)&&feed>0);
cmd=sprintf('M21G90 G01 X%.4fY%.4fZ%.4fA%.4fB%.4fC%.4fF%.2f\r\n',q,feed);
end
