%% Dry run of build_model.m against a mock Simulink authoring API (Octave/CI, no Simulink)
% Catches what Simulink would reject while authoring: unknown library paths, misspelled block parameters, lines to
% missing blocks/ports, double-driven or unconnected inputs, MATLAB Function signatures that do not match the wiring.
% Behaviour of the diagram is covered by test_model_blocks.m; the real .slx is checked by test_simulink_model.m.
here = fileparts(mfilename('fullpath'));
if exist('OCTAVE_VERSION', 'builtin') == 0 && license('test', 'Simulink')
    fprintf('Simulink present: dry run skipped (test_simulink_model.m builds the real model)\n');
    return
end
addpath(fullfile(here, 'mock_simulink'), fullfile(here, '..'));
mock_sl('reset');
build_model();
R = mock_sl('state');
fprintf('build_model dry run: %d blocks, %d lines, saved %s\n', numel(R.blocks), numel(R.lines), R.saved);
paths = cellfun(@(b) b.path, R.blocks, 'UniformOutput', false);
for need = {'helix_drive/Controller', 'helix_drive/Plant/derivatives', 'helix_drive/Sensors', 'helix_drive/Plant/x'}
    assert(any(strcmp(paths, need{1})), 'missing block %s', need{1});
end
ctrl = R.blocks{strcmp(paths, 'helix_drive/Controller')};
assert(ctrl.nin == 2 && ctrl.nout == 3, 'Controller should have 2 inputs and 3 outputs');
assert(all(isfield(R.ws, {'p', 'pm', 'Ts', 'q0'})), 'model workspace incomplete');
mock_sl('reset');
build_ctrl_model();
R = mock_sl('state');
fprintf('build_ctrl_model dry run: %d blocks, %d lines\n', numel(R.blocks), numel(R.lines));
rmpath(fullfile(here, 'mock_simulink'));
