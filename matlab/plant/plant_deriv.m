function dx = plant_deriv(x, duty, pwm_en, vbus, tau_ext, gravity, p, pm)
%PLANT_DERIV State derivative of the joint plant. x = [id; iq; w; th; temp] (motor side, ADR 0001).
%   Same equations as helixdrive/plant.py Plant.deriv; used by the Simulink plant (MATLAB Function block feeding
%   integrators) and by the pure-MATLAB MIL runner.
i_d = x(1); i_q = x(2); w = x(3); th = x(4); temp = x(5);
n = p.ratio; pp = p.pole_pairs;
we = pp * w;
q = th / n; qd = w / n;
if pwm_en
    [vd, vq] = v_dq(th, duty, vbus, pp);
    did = (vd - p.r_phase * i_d + we * p.l_phase * i_q) / p.l_phase;
    diq = (vq - p.r_phase * i_q - we * p.l_phase * i_d - we * p.lambda_pm) / p.l_phase;
else
    did = 0; diq = 0;   % bridge off: phases float, currents held at zero
end
te = 1.5 * pp * p.lambda_pm * i_q;
if gravity, tau_g = p.mgl * cos(q); else, tau_g = 0; end
tau_f = p.coulomb_out * tanh(qd / pm.coulomb_smoothing) + p.viscous_out * qd;
dw = (te - p.b_motor * w + (tau_g + tau_ext - tau_f) / n) / p.j_tot;
ploss = 1.5 * p.r_phase * (i_d^2 + i_q^2);
dtemp = (ploss - (temp - pm.ambient) / pm.rth) / pm.cth;
dx = [did; diq; dw; w; dtemp];
end

function [vd, vq] = v_dq(th, duty, vbus, pp)
v = duty(:).' * vbus;
vn = sum(v) / 3;
va = v(1) - vn; vb = v(2) - vn;
al = va; be = (va + 2 * vb) / sqrt(3);
the = pp * th;
vd = al * cos(the) + be * sin(the);
vq = be * cos(the) - al * sin(the);
end
