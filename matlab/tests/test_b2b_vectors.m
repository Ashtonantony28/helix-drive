%% Back-to-back: MATLAB controller (Simulink MATLAB Function body) vs committed reference vectors
% Runs in MATLAB (runtests) and in Octave (CI). Both sides are float64; the CSV stores 9 significant digits, so
% the tolerance is 1e-6 on duties and iq_ref (observed ~5e-9) and the state must match every tick (ADR 0003).
here = fileparts(mfilename('fullpath'));
addpath(fullfile(here, '..'), fullfile(here, '..', 'ctrl'));
V = dlmread(fullfile(here, '..', '..', 'vectors', 'b2b_step.csv'), ',', 1, 0);
% columns: k enable cmd_pos adc_a adc_b enc_raw enc_out_raw vbus temp_c pwm duty_a duty_b duty_c iq_ref state
p = drive_params();
s = drivectl_init(p);
s.enable_req = true;
cmd_set = false;
worst = 0;
for k = 1:size(V, 1)
    if ~cmd_set && ~isnan(V(k, 3))
        s.cmd.mode = 0; s.cmd.pos_target = V(k, 3); cmd_set = true;
    end
    m = struct('adc_a', V(k, 4), 'adc_b', V(k, 5), 'enc_raw', V(k, 6), 'enc_out_raw', V(k, 7), ...
               'enc_valid', true, 'vbus', V(k, 8), 'temp_c', V(k, 9));
    [s, pwm, duty] = drivectl_step(s, m, p);
    assert(s.state == V(k, 15), sprintf('state mismatch at tick %d: %d vs %d', k - 1, s.state, V(k, 15)));
    assert(pwm == (V(k, 10) == 1), sprintf('pwm mismatch at tick %d', k - 1));
    worst = max([worst, abs(duty - V(k, 11:13)), abs(s.t.iq_ref - V(k, 14))]);
end
fprintf('b2b vectors: %d ticks, worst abs difference %.3g\n', size(V, 1), worst);
assert(worst <= 1e-6, sprintf('worst difference %.3g exceeds 1e-6', worst));
assert(s.state == 3);
