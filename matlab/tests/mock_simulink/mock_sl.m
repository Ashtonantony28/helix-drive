function out = mock_sl(op, varargin)
%MOCK_SL Registry behind the Octave stand-in for the Simulink authoring API (tests/mock_simulink).
%   It records blocks, parameters and lines and enforces what Simulink would reject: unknown library paths,
%   duplicate block names, misspelled parameter names, lines to missing blocks or ports, inputs driven twice,
%   and (at save) unconnected inputs. It does not simulate; emulate_model.m covers behaviour.
persistent R
if isempty(R) || strcmp(op, 'reset')
    R = struct('blocks', {{}}, 'lines', {{}}, 'ws', struct(), 'model', '', 'saved', '', 'params', struct());
    if strcmp(op, 'reset'), out = []; return; end
end
switch op
    case 'state'
        out = R;
    case 'new'
        R.model = varargin{1};
    case 'add'
        [path, lib] = deal(varargin{1:2});
        assert(isempty(find_block(R, path)), 'mock:dup', 'duplicate block %s', path);
        sys = fileparts(path);
        assert(strcmp(sys, R.model) || ~isempty(find_block(R, sys)), 'mock:sys', 'no parent system for %s', path);
        b = struct('path', path, 'lib', lib, 'params', struct(), 'nin', 0, 'nout', 0, 'mfb_in', {{}}, 'mfb_out', {{}});
        [b.nin, b.nout] = lib_ports(lib, b.params);
        R.blocks{end + 1} = b;
        if strcmp(lib, 'simulink/Ports & Subsystems/Subsystem')
            R = mock_add_inner(R, [path '/In1'], 'simulink/Sources/In1');
            R = mock_add_inner(R, [path '/Out1'], 'simulink/Sinks/Out1');
            R.lines{end + 1} = struct('sys', path, 'src', 'In1', 'sp', 1, 'dst', 'Out1', 'dp', 1);
        end
    case 'set'
        path = varargin{1}; nv = varargin{2};
        if strcmp(path, R.model)
            allowed = {'SolverType', 'Solver', 'FixedStep', 'StopTime', 'SaveOutput', 'SaveTime', ...
                       'ReturnWorkspaceOutputs', 'SystemTargetFile', 'TargetLang', 'ProdHWDeviceType', ...
                       'GenerateReport', 'GenCodeOnly', 'SimulationMode', 'LoadExternalInput', 'ExternalInput', ...
                       'SignalLogging', 'TargetLangStandard', 'MaxIdLength', 'SupportContinuousTime', 'SaveFormat'};
            for k = 1:2:numel(nv)
                assert(any(strcmp(nv{k}, allowed)), 'mock:param', 'unknown model parameter %s', nv{k});
                R.params.(nv{k}) = nv{k + 1};
            end
            return
        end
        i = find_block(R, path);
        assert(~isempty(i), 'mock:noblock', 'set_param on missing block %s', path);
        b = R.blocks{i};
        allowed = lib_params(b.lib);
        for k = 1:2:numel(nv)
            assert(any(strcmp(nv{k}, allowed)), 'mock:param', 'block %s (%s) has no parameter %s', path, b.lib, nv{k});
            b.params.(nv{k}) = nv{k + 1};
        end
        if ~strcmp(b.lib, 'simulink/User-Defined Functions/MATLAB Function')
            [b.nin, b.nout] = lib_ports(b.lib, b.params);
        end
        R.blocks{i} = b;
    case 'mfb'   % (path, inputs, outputs) or (path, param_name) to turn an input into a parameter
        i = find_block(R, varargin{1});
        b = R.blocks{i};
        if numel(varargin) == 3
            b.mfb_in = varargin{2}; b.mfb_out = varargin{3};
        else
            j = find(strcmp(b.mfb_in, varargin{2}));
            assert(~isempty(j), 'mock:mfb', '%s has no argument %s', varargin{1}, varargin{2});
            b.mfb_in(j) = [];
        end
        b.nin = numel(b.mfb_in); b.nout = numel(b.mfb_out);
        R.blocks{i} = b;
    case 'delete_block'
        i = find_block(R, varargin{1});
        assert(~isempty(i), 'mock:noblock', 'delete_block on missing %s', varargin{1});
        R.blocks(i) = [];
    case 'delete_line'
        [sys, src, dst] = deal(varargin{1:3});
        [sb, sp] = split_port(src); [db, dp] = split_port(dst);
        for k = 1:numel(R.lines)
            L = R.lines{k};
            if strcmp(L.sys, sys) && strcmp(L.src, sb) && L.sp == sp && strcmp(L.dst, db) && L.dp == dp
                R.lines(k) = []; return
            end
        end
        error('mock:noline', 'no line %s -> %s in %s', src, dst, sys);
    case 'add_line'
        [sys, src, dst] = deal(varargin{1:3});
        [sb, sp] = split_port(src); [db, dp] = split_port(dst);
        R = refresh_subsystems(R);
        si = find_block(R, [sys '/' sb]); di = find_block(R, [sys '/' db]);
        assert(~isempty(si), 'mock:noblock', 'add_line: no block %s/%s', sys, sb);
        assert(~isempty(di), 'mock:noblock', 'add_line: no block %s/%s', sys, db);
        assert(sp >= 1 && sp <= R.blocks{si}.nout, 'mock:port', '%s/%s has %d outputs, asked for %d', sys, sb, R.blocks{si}.nout, sp);
        assert(dp >= 1 && dp <= R.blocks{di}.nin, 'mock:port', '%s/%s has %d inputs, asked for %d', sys, db, R.blocks{di}.nin, dp);
        for k = 1:numel(R.lines)
            L = R.lines{k};
            assert(~(strcmp(L.sys, sys) && strcmp(L.dst, db) && L.dp == dp), 'mock:twice', ...
                   'input %s/%s:%d is already driven', sys, db, dp);
        end
        R.lines{end + 1} = struct('sys', sys, 'src', sb, 'sp', sp, 'dst', db, 'dp', dp);
    case 'assignin'
        R.ws.(varargin{1}) = varargin{2};
    case 'save'
        R = refresh_subsystems(R);
        for i = 1:numel(R.blocks)
            b = R.blocks{i};
            sys = fileparts(b.path); [~, nm] = fileparts(b.path);
            nm = b.path(numel(sys) + 2:end);
            for pidx = 1:b.nin
                hit = false;
                for k = 1:numel(R.lines)
                    L = R.lines{k};
                    hit = hit || (strcmp(L.sys, sys) && strcmp(L.dst, nm) && L.dp == pidx);
                end
                assert(hit, 'mock:open', 'unconnected input %s:%d', b.path, pidx);
            end
        end
        R.saved = varargin{1};
end
end

function R = mock_add_inner(R, path, lib)
b = struct('path', path, 'lib', lib, 'params', struct(), 'nin', 0, 'nout', 0, 'mfb_in', {{}}, 'mfb_out', {{}});
[b.nin, b.nout] = lib_ports(lib, b.params);
R.blocks{end + 1} = b;
end

function i = find_block(R, path)
i = [];
for k = 1:numel(R.blocks)
    if strcmp(R.blocks{k}.path, path), i = k; return; end
end
end

function [b, p] = split_port(s)
k = find(s == '/', 1, 'last');
b = s(1:k - 1); p = str2double(s(k + 1:end));
end

function R = refresh_subsystems(R)
for i = 1:numel(R.blocks)
    if strcmp(R.blocks{i}.lib, 'simulink/Ports & Subsystems/Subsystem')
        pre = [R.blocks{i}.path '/'];
        nin = 0; nout = 0;
        for k = 1:numel(R.blocks)
            pk = R.blocks{k}.path;
            if strncmp(pk, pre, numel(pre)) && ~any(pk(numel(pre) + 1:end) == '/')
                nin = nin + strcmp(R.blocks{k}.lib, 'simulink/Sources/In1');
                nout = nout + strcmp(R.blocks{k}.lib, 'simulink/Sinks/Out1');
            end
        end
        R.blocks{i}.nin = nin; R.blocks{i}.nout = nout;
    end
end
end

function [nin, nout] = lib_ports(lib, prm)
switch lib
    case 'simulink/Sources/From Workspace', nin = 0; nout = 1;
    case 'simulink/Sources/In1', nin = 0; nout = 1;
    case 'simulink/Sources/Constant', nin = 0; nout = 1;
    case 'simulink/Sinks/Out1', nin = 1; nout = 0;
    case 'simulink/Sinks/To Workspace', nin = 1; nout = 0;
    case {'simulink/Discrete/Unit Delay', 'simulink/Discrete/Zero-Order Hold'}, nin = 1; nout = 1;
    case 'simulink/User-Defined Functions/MATLAB Function', nin = 1; nout = 1;
    case 'simulink/Ports & Subsystems/Subsystem', nin = 1; nout = 1;
    case 'simulink/Continuous/Integrator'
        nin = 1 + (isfield(prm, 'ExternalReset') && ~strcmp(prm.ExternalReset, 'none')); nout = 1;
    case 'simulink/Signal Routing/Demux'
        nin = 1; nout = 2;
        if isfield(prm, 'Outputs'), v = str2num(prm.Outputs); nout = max(numel(v), (numel(v) == 1) * v); end %#ok<ST2NM>
    case 'simulink/Signal Routing/Mux'
        nin = 2; nout = 1;
        if isfield(prm, 'Inputs'), nin = str2double(prm.Inputs); end
    case 'simulink/Logic and Bit Operations/Logical Operator'
        nin = 2; nout = 1;
        if isfield(prm, 'Inputs'), nin = str2double(prm.Inputs); end
    otherwise
        error('mock:lib', 'library block %s is not on the allow-list (typo?)', lib);
end
end

function a = lib_params(lib)
common = {'Position', 'SampleTime', 'Name'};
switch lib
    case 'simulink/Sources/From Workspace', a = {'VariableName', 'Interpolate', 'OutputAfterFinalValue'};
    case 'simulink/Sources/Constant', a = {'Value', 'OutDataTypeStr'};
    case 'simulink/Sources/In1', a = {'Port', 'PortDimensions', 'OutDataTypeStr'};
    case 'simulink/Sinks/Out1', a = {'Port'};
    case 'simulink/Sinks/To Workspace', a = {'VariableName', 'SaveFormat', 'MaxDataPoints'};
    case 'simulink/Discrete/Unit Delay', a = {'InitialCondition'};
    case 'simulink/Discrete/Zero-Order Hold', a = {};
    case 'simulink/Continuous/Integrator', a = {'InitialCondition', 'ExternalReset', 'InitialConditionSource'};
    case 'simulink/Signal Routing/Demux', a = {'Outputs'};
    case 'simulink/Signal Routing/Mux', a = {'Inputs'};
    case 'simulink/Logic and Bit Operations/Logical Operator', a = {'Operator', 'Inputs'};
    case 'simulink/Ports & Subsystems/Subsystem', a = {'TreatAsAtomicUnit'};
    otherwise, a = {};
end
a = [common a];
end
