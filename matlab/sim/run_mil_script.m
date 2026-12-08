function log = run_mil_script(duration, events)
%RUN_MIL_SCRIPT Closed-loop MIL in plain MATLAB/Octave (no Simulink): controller + plant, lock-stepped at the
%current-loop rate with the one-tick PWM delay. Same loop as helixdrive/sim.py; used to check the .m port against
%the Python twin in CI and as the reference the Simulink model must reproduce.
%   events: cell array of {t, action} with action in {'enable', 'pos', value} ...
%   Example: log = run_mil_script(2.0, {{0, 'enable'}, {0.5, 'pos', -pi/2 + 0.5}, {1.3, 'pos', -pi/2}});
here = fileparts(mfilename('fullpath'));
addpath(fullfile(here, '..'), fullfile(here, '..', 'ctrl'), fullfile(here, '..', 'plant'));
p = drive_params();
pm = plant_params();
q0 = -pi / 2;
x = [0; 0; 0; q0 * p.ratio; pm.ambient];
s = drivectl_init(p);
n = round(duration / p.ts);
log = struct('t', zeros(n, 1), 'q_true', zeros(n, 1), 'iq', zeros(n, 1), 'iq_ref', zeros(n, 1), ...
             'p_ref', zeros(n, 1), 'state', zeros(n, 1));
duty = [0.5 0.5 0.5]; pwm = false;
ei = 1;
for k = 1:n
    t = (k - 1) * p.ts;
    while ei <= numel(events) && events{ei}{1} <= t + 1e-12
        ev = events{ei};
        switch ev{2}
            case 'enable', s.enable_req = true;
            case 'pos', s.cmd.mode = 0; s.cmd.pos_target = ev{3};
            case 'vel', s.cmd.mode = 1; s.cmd.vel_target = ev{3};
            case 'tau', s.cmd.mode = 2; s.cmd.tau_target = ev{3};
        end
        ei = ei + 1;
    end
    m = plant_sense(x, p.vbus_nom, p, pm);
    [s, pwm_new, duty_new] = drivectl_step(s, m, p);
    log.t(k) = t; log.q_true(k) = x(4) / p.ratio; log.iq(k) = s.t.iq; log.iq_ref(k) = s.t.iq_ref;
    log.p_ref(k) = s.t.p_ref; log.state(k) = s.state;
    x = plant_step(x, p.ts, duty, pwm, p.vbus_nom, 0, true, p, pm);   % previous duties act this tick
    pwm = pwm_new; duty = duty_new;
end
end
