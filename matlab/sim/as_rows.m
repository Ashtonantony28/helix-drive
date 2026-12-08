function y = as_rows(v)
%AS_ROWS Logged Simulink signal -> [samples x width] matrix, whatever logging shape Simulink chose.
%   To Workspace "Array" stores a 2-D (e.g. 5x1) signal as 5x1xN; a Dataset/timeseries element stores N x w or
%   w x 1 x N. Both become N x w here.
if isa(v, 'timeseries'), v = v.Data; end
if ndims(v) == 3
    s = size(v);
    y = reshape(permute(v, [3 1 2]), s(3), s(1) * s(2));
else
    y = v;
end
end
