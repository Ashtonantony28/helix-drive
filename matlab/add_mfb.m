function add_mfb(path, src_file, position, params)
%ADD_MFB Add a MATLAB Function block whose body is the function in src_file; arguments named in params become
%block parameters (resolved from the model workspace) instead of input ports.
add_block('simulink/User-Defined Functions/MATLAB Function', path, 'Position', position);
rt = sfroot;
chart = rt.find('-isa', 'Stateflow.EMChart', 'Path', path);
chart.Script = fileread(src_file);
for k = 1:numel(params)
    d = chart.find('-isa', 'Stateflow.Data', 'Name', params{k});
    d.Scope = 'Parameter';
end
end
