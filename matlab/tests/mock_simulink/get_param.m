function v = get_param(path, name)
if strcmp(name, 'ModelWorkspace')
    v = struct('assignin', @(n, x) mock_sl('assignin', n, x));
    return
end
R = mock_sl('state');
if strcmp(path, R.model), v = R.params.(name); return; end
error('mock:get', 'get_param(%s, %s) not mocked', path, name);
end
