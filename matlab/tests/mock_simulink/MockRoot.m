classdef MockRoot < handle
    methods
        function c = find(obj, varargin)
            c = MockChart(varargin{4});
        end
    end
end
