function x = plant_step(x, dt, duty, pwm_en, vbus, tau_ext, gravity, p, pm)
%PLANT_STEP Advance the plant one tick with RK4 substeps (same integrator as helixdrive/plant.py).
if ~pwm_en
    x(1) = 0; x(2) = 0;
end
h = dt / pm.substeps;
for k = 1:pm.substeps
    k1 = plant_deriv(x, duty, pwm_en, vbus, tau_ext, gravity, p, pm);
    k2 = plant_deriv(x + 0.5 * h * k1, duty, pwm_en, vbus, tau_ext, gravity, p, pm);
    k3 = plant_deriv(x + 0.5 * h * k2, duty, pwm_en, vbus, tau_ext, gravity, p, pm);
    k4 = plant_deriv(x + h * k3, duty, pwm_en, vbus, tau_ext, gravity, p, pm);
    x = x + (h / 6) * (k1 + 2 * k2 + 2 * k3 + k4);
end
end
