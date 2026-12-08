%% Closed-loop MIL: plain-MATLAB controller + plant vs the Python twin on the b2b scenario
% Same equations, same integrator (RK4, 4 substeps), same event times, float64 on both sides: the trajectories must
% agree to 1e-9 rad in joint angle and the state sequence must be identical (CSV stores 12 significant digits).
here = fileparts(mfilename('fullpath'));
addpath(fullfile(here, '..', 'sim'));
R = dlmread(fullfile(here, '..', '..', 'vectors', 'mil_b2b_closed_loop.csv'), ',', 1, 0);
log = run_mil_script(0.45, {{0, 'enable'}, {0.33, 'pos', -pi / 2 + 0.2}});
idx = 1:20:numel(log.t);
dq = max(abs(log.q_true(idx) - R(:, 2)));
fprintf('MIL closed loop: %d samples, max |q - q_python| = %.3g rad\n', numel(idx), dq);
assert(isequal(log.state(idx), R(:, 6)), 'state sequence differs from the Python twin');
assert(dq <= 1e-9, sprintf('joint angle differs by %.3g rad', dq));
