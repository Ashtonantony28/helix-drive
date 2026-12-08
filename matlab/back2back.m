function res = back2back(varargin)
%BACK2BACK Run helix_drive_ctrl over vectors/b2b_step.csv in Normal mode and, with Embedded Coder, in SIL mode
%(generated C compiled for the host), and compare both with the committed reference outputs.
%   Tolerances (ADR 0003): duties and iq_ref within 1e-6 (CSV holds 9 significant digits; float64 everywhere),
%   identical state and PWM-enable sequences.
root = setup_paths();
addpath(fullfile(root, 'sim'));
mdl = build_ctrl_model();
load_system(fullfile(root, 'out', [mdl '.slx']));
p = drive_params();
V = readmatrix(fullfile(root, '..', 'vectors', 'b2b_step.csv'));
% columns: k enable cmd_pos adc_a adc_b enc_raw enc_out_raw vbus temp_c pwm duty_a duty_b duty_c iq_ref state
n = size(V, 1);
t = V(:, 1) * p.ts;
meas = [V(:, 4:7), ones(n, 1), V(:, 8:9)];
have = ~isnan(V(:, 3));
first = find(have, 1);
cmd = zeros(n, 8);
cmd(:, 1) = V(:, 2);
cmd(first:end, 3) = V(first, 3);
cmd(first:end, 8) = 1;
modes = {'normal'};
if license('test', 'RTW_Embedded_Coder') && ~any(strcmp(varargin, 'normal'))
    modes{end + 1} = 'software-in-the-loop (sil)';
end
for k = 1:numel(modes)
    in = Simulink.SimulationInput(mdl);
    in = in.setModelParameter('SimulationMode', modes{k}, 'StopTime', num2str(t(end), 17));
    if k > 1
        % SIL compiles the ARM-targeted code for the host: portable word sizes keep the ARM int/long sizes.
        in = in.setModelParameter('SystemTargetFile', 'ert.tlc', 'ProdHWDeviceType', 'ARM Compatible->ARM Cortex-M', ...
                                  'PortableWordSizes', 'on');
    end
    in = in.setExternalInput([t, meas, cmd]);
    out = sim(in);
    y = [as_rows(out.yout{1}.Values), as_rows(out.yout{2}.Values), as_rows(out.yout{3}.Values)];
    % columns: pwm_en duty(3) telem(6) = [q iq iq_ref p_ref state faults]
    r.mode = modes{k};
    r.ticks = size(y, 1);
    r.worst = max(max(abs([y(:, 2:4) - V(:, 11:13), y(:, 7) - V(:, 14)])));
    r.state_match = isequal(y(:, 9), V(:, 15));
    r.pwm_match = isequal(y(:, 1) > 0.5, V(:, 10) == 1);
    fprintf('back-to-back %-28s %d ticks, worst %.3g, states %d, pwm %d\n', r.mode, r.ticks, r.worst, ...
            r.state_match, r.pwm_match);
    assert(r.state_match && r.pwm_match && r.worst <= 1e-6, 'back-to-back failed in %s mode', r.mode);
    res(k) = r; %#ok<AGROW>
end
end
