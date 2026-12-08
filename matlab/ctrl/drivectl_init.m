function s = drivectl_init(p)
%DRIVECTL_INIT Controller state, line-for-line port of dc_drive_init (firmware/lib/drivectl/src/drive.c).
%   s = drivectl_init(drive_params()) returns the state struct passed to drivectl_step.
%   Code-generation compatible (fixed-size struct, double precision). ADR 0003.
s = struct();
s.state = 0;            % 0 IDLE, 1 CAL_ADC, 2 ALIGN, 3 RUN, 4 FAULT
s.faults = 0;           % bit mask, DC_F_* in drive.h
s.tick = 0;
s.phase_tick = 0;
s.enable_req = false;
s.cmd = struct('mode', 0, 'pos_target', 0, 'vel_target', 0, 'tau_target', 0, 'tau_ff', 0);
s.adc_sum = [0 0];
s.adc_off = [p.adc_mid p.adc_mid];
s.theta_e_off = 0;
s.q_bias = 0;
s.aligned = false;
s.enc = struct('counts', 0, 'last_raw', 0, 'pll_res', 0, 'w_est', 0, 'primed', false);
s.pi_d = 0;             % integrator states
s.pi_q = 0;
s.pi_vel = 0;
s.traj_p = 0;
s.traj_v = 0;
s.vel_cmd_ramp = 0;
s.iq_ref_hold = 0;
s.vel_ref_hold = 0;
s.t = struct('ia', 0, 'ib', 0, 'id', 0, 'iq', 0, 'vd', 0, 'vq', 0, 'id_ref', 0, 'iq_ref', 0, ...
             'vel_ref', 0, 'q', 0, 'qd', 0, 'p_ref', 0, 'theta_e', 0, 'iq_limit', 0);
end
