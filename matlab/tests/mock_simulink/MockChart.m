classdef MockChart < handle
    % Stand-in for Stateflow.EMChart: setting Script parses the function signature into ports.
    properties
        Path = '';
        Script = '';
    end
    methods
        function obj = MockChart(path)
            obj.Path = path;
        end
        function set.Script(obj, txt)
            tok = regexp(txt, 'function\s*\[?([^\]=]*)\]?\s*=\s*\w+\(([^)]*)\)', 'tokens', 'once');
            assert(~isempty(tok), 'mock:script', 'no function signature in script for %s', obj.Path);
            outs = strtrim(strsplit(strtrim(tok{1}), {',', ' '}));
            ins = strtrim(strsplit(tok{2}, ','));
            outs = outs(~cellfun(@isempty, outs));
            mock_sl('mfb', obj.Path, ins, outs);
            obj.Script = txt;
        end
        function d = find(obj, varargin)
            d = MockData(obj.Path, varargin{4});
        end
    end
end
