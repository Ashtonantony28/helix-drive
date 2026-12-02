%% Simulink block bodies + diagram timing (emulated) vs the Python twin on the b2b closed-loop scenario
% Checks the MATLAB Function block wrappers (command latching on seq, telemetry layout, column duties) and the
% diagram's sample-time/delay structure without Simulink. Tolerance as test_mil_closed_loop (float64 both sides).
here = fileparts(mfilename('fullpath'));
addpath(fullfile(here, '..'), fullfile(here, '..', 'sim'));
p = drive_params();
R = dlmread(fullfile(here, '..', '..', 'vectors', 'mil_b2b_closed_loop.csv'), ',', 1, 0);
cmd_in = mil_commands({{0, 'enable'}, {0.33, 'pos', -pi / 2 + 0.2}}, p.ts);
log = emulate_model(0.45, cmd_in);
idx = 1:20:numel(log.t);
q = log.x(idx, 4) / p.ratio;
dq = max(abs(q - R(:, 2)));
fprintf('model blocks (emulated diagram): %d samples, max |q - q_python| = %.3g rad\n', numel(idx), dq);
assert(isequal(log.telem(idx, 5), R(:, 6)), 'state sequence differs from the Python twin');
assert(dq <= 1e-9, sprintf('joint angle differs by %.3g rad', dq));
