classdef MockData < handle
    properties
        Path = '';
        Name = '';
        Scope = 'Input';
    end
    methods
        function obj = MockData(path, name)
            obj.Path = path; obj.Name = name;
        end
        function set.Scope(obj, v)
            if strcmp(v, 'Parameter'), mock_sl('mfb', obj.Path, obj.Name); end
            obj.Scope = v;
        end
    end
end
