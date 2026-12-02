function log = emulate_model(duration, cmd_in)
%EMULATE_MODEL Execute the helix_drive.slx block diagram by hand, using the same block bodies the MATLAB Function
%blocks run: Commands (zero-order lookup) -> Controller -> Unit Delays -> Plant (derivatives + integrators, ode4 at
%Ts/substeps, currents held in reset while the bridge is off) -> ZOH -> Sensors. It exists so the block wrappers and
%the diagram's timing can be checked in Octave/CI, where Simulink is not available; run_mil.m checks the real .slx.
here = fileparts(mfilename('fullpath'));
addpath(fullfile(here, '..'), fullfile(here, '..', 'ctrl'), fullfile(here, '..', 'plant'), fullfile(here, '..', 'blocks'));
clear drivectl_block   % reset the Controller block's persistent state (a fresh simulation)
p = drive_params();
pm = plant_params();
x = [0; 0; 0; -pi / 2 * p.ratio; pm.ambient];
n = round(duration / p.ts);
h = p.ts / pm.substeps;
pwm_d = 0; duty_d = [0.5; 0.5; 0.5];          % Unit Delay initial conditions
log = struct('t', zeros(n, 1), 'telem', zeros(n, 6), 'x', zeros(n, 5));
for k = 1:n
    t = (k - 1) * p.ts;
    row = find(cmd_in(:, 1) <= t, 1, 'last');
    meas = sensors_block(x, p, pm);
    [pwm, duty, telem] = drivectl_block(meas, cmd_in(row, 2:end), p);
    log.t(k) = t; log.telem(k, :) = telem.'; log.x(k, :) = x.';
    if pwm_d < 0.5, x(1:2) = 0; end            % Integrator level reset
    for j = 1:pm.substeps                      % ode4
        k1 = plant_deriv_block(x, duty_d, pwm_d, 0, p, pm);
        k2 = plant_deriv_block(x + 0.5 * h * k1, duty_d, pwm_d, 0, p, pm);
        k3 = plant_deriv_block(x + 0.5 * h * k2, duty_d, pwm_d, 0, p, pm);
        k4 = plant_deriv_block(x + h * k3, duty_d, pwm_d, 0, p, pm);
        x = x + (h / 6) * (k1 + 2 * k2 + 2 * k3 + k4);
    end
    pwm_d = pwm; duty_d = duty;
end
end
