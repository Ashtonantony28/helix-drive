function [pwm_en, duty, telem] = drivectl_block(meas, cmd, p)
%DRIVECTL_BLOCK Body of the Simulink "Controller" MATLAB Function block (and the code-generation unit).
%   meas = [adc_a adc_b enc_raw enc_out_raw enc_valid vbus temp_c]
%   cmd  = [enable mode pos vel tau tau_ff clear seq]; a new set-point is applied when seq changes, which mirrors
%          dc_drive_set_cmd() being called on a host message.
%   telem = [q iq iq_ref p_ref state faults]
%#codegen
persistent s last_seq
if isempty(s)
    s = drivectl_init(p);
    last_seq = 0;
end
s.enable_req = cmd(1) > 0.5;
if cmd(7) > 0.5
    s = drivectl_clear(s);
end
if cmd(8) ~= last_seq
    s.cmd.mode = cmd(2);
    s.cmd.pos_target = cmd(3);
    s.cmd.vel_target = cmd(4);
    s.cmd.tau_target = cmd(5);
    s.cmd.tau_ff = cmd(6);
    last_seq = cmd(8);
end
m = struct('adc_a', meas(1), 'adc_b', meas(2), 'enc_raw', meas(3), 'enc_out_raw', meas(4), ...
           'enc_valid', meas(5) > 0.5, 'vbus', meas(6), 'temp_c', meas(7));
[s, pwm, d] = drivectl_step(s, m, p);
pwm_en = double(pwm);
duty = d(:);
telem = [s.t.q; s.t.iq; s.t.iq_ref; s.t.p_ref; s.state; s.faults];
end
