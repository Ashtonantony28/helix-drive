%% Simulink: build helix_drive.slx, simulate, compare with the Python twin; controller model back-to-back
% Needs Simulink (MATLAB Online or the Queen's desktop licence). Skipped in Octave/CI, where test_model_blocks.m
% and test_build_model_dryrun.m stand in for it.
if exist('OCTAVE_VERSION', 'builtin') || ~license('test', 'Simulink')
    fprintf('Simulink not available: skipped\n');
    return
end
here = fileparts(mfilename('fullpath'));
addpath(fullfile(here, '..'));
res = run_mil();
assert(res.max_dq <= 1e-6 && res.state_match);
b = back2back('normal');
assert(b(1).state_match && b(1).worst <= 1e-6);
