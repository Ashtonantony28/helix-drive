function dx = plant_deriv_block(x, duty, pwm_en, tau_ext, p, pm)
%PLANT_DERIV_BLOCK Body of the Simulink "Plant/derivatives" MATLAB Function block (continuous).
dx = plant_deriv(x, duty, pwm_en > 0.5, p.vbus_nom, tau_ext, true, p, pm);
end
