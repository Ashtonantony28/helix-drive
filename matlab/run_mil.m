function res = run_mil(varargin)
%RUN_MIL Build helix_drive.slx, simulate the b2b closed-loop scenario, and check it against the Python twin.
%   res = run_mil()            builds the model, runs it, asserts, writes out/mil_b2b.png
%   res = run_mil('nobuild')   reuses an already built model
%   Pass criteria (ADR 0003): joint angle within 1e-6 rad of vectors/mil_b2b_closed_loop.csv at every logged
%   sample and the same state sequence. Both sides are float64 with the same RK4 step, so the observed gap is
%   expected to be ~1e-11 rad; 1e-6 leaves room for compiler differences in the MATLAB Function JIT.
root = setup_paths();
addpath(fullfile(root, 'sim'));
mdl = 'helix_drive';
if ~any(strcmp(varargin, 'nobuild')) || ~bdIsLoaded(mdl)
    build_model();
end
load_system(fullfile(root, 'out', [mdl '.slx']));
p = drive_params();
dur = 0.45;
cmd_in = mil_commands({{0, 'enable'}, {0.33, 'pos', -pi / 2 + 0.2}}, p.ts);
in = Simulink.SimulationInput(mdl);
in = in.setVariable('cmd_in', cmd_in, 'Workspace', mdl);
in = in.setModelParameter('StopTime', num2str(dur - p.ts / 2, 17));
tic; out = sim(in); wall = toc;
telem = as_rows(out.telem); x = as_rows(out.x);
R = readmatrix(fullfile(root, '..', 'vectors', 'mil_b2b_closed_loop.csv'));
idx = 1:20:size(x, 1);
q = x(idx, 4) / p.ratio;
res.samples = numel(idx);
res.max_dq = max(abs(q - R(:, 2)));
res.state_match = isequal(telem(idx, 5), R(:, 6));
res.wall_s = wall;
fprintf('Simulink MIL: %d samples, max |q - q_python| = %.3g rad, states match: %d, %.1f s wall\n', ...
        res.samples, res.max_dq, res.state_match, wall);

t = (0:size(x, 1) - 1).' * p.ts;
f = figure('Visible', 'off', 'Position', [100 100 900 600]);
subplot(2, 1, 1);
plot(t, x(:, 4) / p.ratio, 'LineWidth', 1.2); hold on;
plot(R(:, 1), R(:, 2), '--', 'LineWidth', 1.2); plot(t, telem(:, 4), ':', 'LineWidth', 1.2);
ylabel('joint angle [rad]'); legend('Simulink', 'Python twin', 'trajectory ref', 'Location', 'best'); grid on;
title('Helix Drive closed loop, Simulink model vs Python twin');
subplot(2, 1, 2);
plot(t, telem(:, 2), t, telem(:, 3)); ylabel('i_q [A]'); xlabel('t [s]'); legend('i_q', 'i_q ref'); grid on;
exportgraphics(f, fullfile(root, 'out', 'mil_b2b.png'));
close(f);

assert(res.state_match, 'state sequence differs from the Python twin');
assert(res.max_dq <= 1e-6, sprintf('joint angle differs by %.3g rad', res.max_dq));
end
