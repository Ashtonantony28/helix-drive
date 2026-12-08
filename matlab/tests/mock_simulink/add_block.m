function add_block(lib, path, varargin)
mock_sl('add', path, lib);
if ~isempty(varargin), mock_sl('set', path, varargin); end
end
