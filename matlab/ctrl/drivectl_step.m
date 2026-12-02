function [s, pwm_en, duty] = drivectl_step(s, m, p)
%DRIVECTL_STEP One current-loop tick. Port of dc_drive_step (drive.c) and helixdrive/ref_ctrl.py.
%   m: struct with adc_a, adc_b, enc_raw, enc_out_raw, enc_valid, vbus, temp_c.
%   Requests (enable, commands, faults) are applied to s by the caller between ticks, as in the C API:
%   s.enable_req, s.cmd, drivectl_clear(s), s.faults = bitor(s.faults, F).
%   Fault bits match drive.h: 1 over-current, 2 under-volt, 4 over-volt, 8 over-temp, 16 encoder, 32 following.
%#codegen
F_FOLLOWING = 32;
IDLE = 0; CAL_ADC = 1; ALIGN = 2; RUN = 3; FAULT = 4;

s.tick = s.tick + 1;
s.t.ia = (m.adc_a - s.adc_off(1)) * p.amps_per_count;
s.t.ib = (m.adc_b - s.adc_off(2)) * p.amps_per_count;
step = 0;
if m.enc_valid
    [s.enc, step] = enc_update(s.enc, m.enc_raw, p);
end
s.faults = bitor(s.faults, check_faults(s, m, step, p));

th_m = m.enc_raw * p.rad_per_count;
theta_e = wrap_pi(p.pole_pairs * th_m - s.theta_e_off);
q = joint_q(s, p);
iq_lim = p.iq_max * clamp((p.temp_trip - m.temp_c) / (p.temp_trip - p.temp_derate_start), 0, 1);
s.t.q = q;
s.t.qd = s.enc.w_est / p.ratio;
s.t.theta_e = theta_e;
s.t.iq_limit = iq_lim;

if s.faults ~= 0 && s.state ~= FAULT
    s = enter(s, FAULT); s = reset_loops(s);
end
if ~s.enable_req && s.state ~= FAULT && s.state ~= IDLE
    s = enter(s, IDLE); s = reset_loops(s);
end

pwm_en = false;
duty = [0.5 0.5 0.5];
entered = false;
switch s.state
    case IDLE
        if s.enable_req && s.faults == 0
            s.adc_sum = [0 0];
            s = enter(s, CAL_ADC);
            entered = true;
        end
    case CAL_ADC
        s.adc_sum = s.adc_sum + [m.adc_a m.adc_b];
        if s.phase_tick + 1 >= p.adc_cal_samples
            s.adc_off = s.adc_sum / p.adc_cal_samples;
            s = reset_loops(s);
            if s.aligned
                s = home_and_run(s, m, p);
            else
                s = enter(s, ALIGN);
            end
            entered = true;
        end
    case ALIGN
        [s.t.id, s.t.iq] = park_ab(s.t.ia, s.t.ib, 0, 1);
        [s, vd, vq] = current_loop(s, p.align_current, 0, 0, m.vbus, p);
        [va, vb] = inv_park(vd, vq, 0, 1);
        duty = svpwm(va, vb, m.vbus);
        pwm_en = true;
        if s.phase_tick + 1 >= p.align_ticks
            s.theta_e_off = wrap_pi(p.pole_pairs * th_m);
            s.aligned = true;
            s = home_and_run(s, m, p);
            entered = true;
        end
    case RUN
        [s.t.id, s.t.iq] = park_ab(s.t.ia, s.t.ib, sin(theta_e), cos(theta_e));
        s = outer_loops(s, q, iq_lim, p, F_FOLLOWING);
        if s.faults ~= 0
            s = enter(s, FAULT); s = reset_loops(s);
            pwm_en = false; duty = [0.5 0.5 0.5];
        else
            we = p.pole_pairs * s.enc.w_est;
            [s, vd, vq] = current_loop(s, 0, s.iq_ref_hold, we, m.vbus, p);
            th_out = theta_e + we * p.ts * p.angle_comp_ticks;
            [va, vb] = inv_park(vd, vq, sin(th_out), cos(th_out));
            duty = svpwm(va, vb, m.vbus);
            pwm_en = true;
            s.t.vel_ref = s.vel_ref_hold;
            s.t.p_ref = s.traj_p;
        end
    otherwise
        % FAULT: bridge off until cleared
end
if ~entered
    s.phase_tick = s.phase_tick + 1;
end
end

% ---------------------------------------------------------------------------------------------------------------
function s = enter(s, st)
s.state = st;
s.phase_tick = 0;
end

function s = reset_loops(s)
s.pi_d = 0; s.pi_q = 0; s.pi_vel = 0;
s.iq_ref_hold = 0; s.vel_ref_hold = 0; s.vel_cmd_ramp = 0;
end

function q = joint_q(s, p)
q = s.enc.counts * (p.rad_per_count / p.ratio) + s.q_bias;
end

function s = home_and_run(s, m, p)
q_out = wrap_pi(m.enc_out_raw * (2 * pi / p.out_enc_counts));
s.enc.counts = m.enc_raw;
s.q_bias = q_out - s.enc.counts * (p.rad_per_count / p.ratio);
s = reset_loops(s);
q = joint_q(s, p);
s.traj_p = q; s.traj_v = 0;
s.cmd.pos_target = q;
s = enter(s, 3);
end

function f = check_faults(s, m, step, p)
f = 0;
ic = -(s.t.ia + s.t.ib);
if max([abs(s.t.ia) abs(s.t.ib) abs(ic)]) > p.overcurrent, f = bitor(f, 1); end
if m.vbus < p.vbus_min, f = bitor(f, 2); end
if m.vbus > p.vbus_max, f = bitor(f, 4); end
if m.temp_c >= p.temp_trip, f = bitor(f, 8); end
if ~m.enc_valid || abs(step) > p.enc_max_step, f = bitor(f, 16); end
end

function [e, step] = enc_update(e, raw, p)
n = p.enc_counts;
step = 0;
if ~e.primed
    e.counts = raw; e.pll_res = 0; e.w_est = 0; e.primed = true;
else
    step = raw - e.last_raw;
    if step >= floor(n / 2)
        step = step - n;
    elseif step < -floor(n / 2)
        step = step + n;
    end
    e.counts = e.counts + step;
    e.pll_res = e.pll_res - step;
    err = -e.pll_res * p.rad_per_count;
    e.w_est = e.w_est + p.pll_ki * p.ts * err;
    e.pll_res = e.pll_res + p.ts * (e.w_est + p.pll_kp * err) / p.rad_per_count;
end
e.last_raw = raw;
end

function [integ, u] = pi_step(integ, kp, ki, ts, err, ff, lo, hi)
cand = integ + ki * ts * err;
u_cand = kp * err + cand + ff;
if ~((u_cand > hi && err > 0) || (u_cand < lo && err < 0))
    integ = cand;
end
u = clamp(kp * err + integ + ff, lo, hi);
end

function [s, vd, vq] = current_loop(s, id_ref, iq_ref, we, vbus, p)
vmax = p.vlimit_fraction * vbus / sqrt(3);
ff_d = -we * p.l_phase * s.t.iq;
ff_q = we * (p.l_phase * s.t.id + p.lambda_pm);
[s.pi_d, vd] = pi_step(s.pi_d, p.cur_kp, p.cur_ki, p.ts, id_ref - s.t.id, ff_d, -vmax, vmax);
qmax = sqrt(max(vmax * vmax - vd * vd, 0));
[s.pi_q, vq] = pi_step(s.pi_q, p.cur_kp, p.cur_ki, p.ts, iq_ref - s.t.iq, ff_q, -qmax, qmax);
vd = clamp(vd, -vmax, vmax);
qmax = sqrt(max(vmax * vmax - vd * vd, 0));
vq = clamp(vq, -qmax, qmax);
s.t.id_ref = id_ref; s.t.iq_ref = iq_ref; s.t.vd = vd; s.t.vq = vq;
end

function s = outer_loops(s, q, iq_lim, p, F_FOLLOWING)
n = p.ratio;
iq_ff = s.cmd.tau_ff / (n * p.kt);
if mod(s.phase_tick, p.position_div) == 0
    dt = p.ts * p.position_div;
    if s.cmd.mode == 0                                   % POSITION
        tgt = clamp(s.cmd.pos_target, p.q_min, p.q_max);
        [s.traj_p, s.traj_v] = traj_step(s.traj_p, s.traj_v, tgt, p.vmax_joint, p.amax_joint, dt);
        e = s.traj_p - q;
        if abs(e) > p.following_error
            s.faults = bitor(s.faults, F_FOLLOWING);
        end
        vj = clamp(p.pos_kp * e + s.traj_v, -p.vmax_joint, p.vmax_joint);
        s.vel_ref_hold = vj * n;
        s.vel_cmd_ramp = s.traj_v;
    elseif s.cmd.mode == 1                               % VELOCITY
        tgt = clamp(s.cmd.vel_target, -p.vmax_joint, p.vmax_joint);
        if (q >= p.q_max && tgt > 0) || (q <= p.q_min && tgt < 0)
            tgt = 0;
        end
        dv = p.amax_joint * dt;
        s.vel_cmd_ramp = s.vel_cmd_ramp + clamp(tgt - s.vel_cmd_ramp, -dv, dv);
        s.vel_ref_hold = s.vel_cmd_ramp * n;
        s.traj_p = q; s.traj_v = s.vel_cmd_ramp;
    else                                                 % TORQUE
        s.traj_p = q; s.traj_v = 0;
        s.vel_cmd_ramp = 0;
    end
end
if mod(s.phase_tick, p.velocity_div) == 0
    if s.cmd.mode == 2
        s.pi_vel = 0;
        s.iq_ref_hold = clamp(s.cmd.tau_target / (n * p.kt) + iq_ff, -iq_lim, iq_lim);
    else
        [s.pi_vel, s.iq_ref_hold] = pi_step(s.pi_vel, p.vel_kp, p.vel_ki, p.ts * p.velocity_div, ...
                                            s.vel_ref_hold - s.enc.w_est, iq_ff, -iq_lim, iq_lim);
    end
end
end

function [pp, v] = traj_step(pp, v, target, vmax, amax, dt)
e = target - pp;
dv = amax * dt;
if abs(e) <= dv * dt && abs(v) <= dv
    pp = target; v = 0;
else
    vbrake = dv * (sqrt(0.25 + 2 * abs(e) / (dv * dt)) - 0.5);
    v_des = sign(e) * min(vmax, vbrake);
    v = v + clamp(v_des - v, -dv, dv);
    pp = pp + v * dt;
end
end

function [d, q] = park_ab(ia, ib, sn, cs)
a = ia;
b = (ia + 2 * ib) / sqrt(3);
d = a * cs + b * sn;
q = b * cs - a * sn;
end

function [a, b] = inv_park(d, q, sn, cs)
a = d * cs - q * sn;
b = d * sn + q * cs;
end

function duty = svpwm(a, b, vbus)
va = a;
vb = -0.5 * a + 0.5 * sqrt(3) * b;
vc = -0.5 * a - 0.5 * sqrt(3) * b;
off = -0.5 * (max([va vb vc]) + min([va vb vc]));
if vbus > 0, inv = 1 / vbus; else, inv = 0; end
duty = [clamp(0.5 + (va + off) * inv, 0, 1), clamp(0.5 + (vb + off) * inv, 0, 1), ...
        clamp(0.5 + (vc + off) * inv, 0, 1)];
end

function y = clamp(x, lo, hi)
y = min(max(x, lo), hi);
end

function r = wrap_pi(a)
r = a - 2 * pi * floor((a + pi) / (2 * pi));
end
