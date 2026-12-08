function m = plant_sense(x, vbus, p, pm)
%PLANT_SENSE Sensor front end: phase-current ADC counts, motor and output encoders (helixdrive/plant.py sense).
th = x(4);
the = p.pole_pairs * th;
al = x(1) * cos(the) - x(2) * sin(the);
be = x(1) * sin(the) + x(2) * cos(the);
ia = al;
ib = -0.5 * al + 0.5 * sqrt(3) * be;
adc = @(i, off) min(max(floor(i / p.amps_per_count + p.adc_mid + off + 0.5), 0), 2 * p.adc_mid - 1);
th_enc = mod(th + pm.enc_mount_offset, 2 * pi);
q = th / p.ratio;
m = struct('adc_a', adc(ia, pm.adc_offset(1)), 'adc_b', adc(ib, pm.adc_offset(2)), ...
           'enc_raw', mod(floor(th_enc / (2 * pi) * p.enc_counts), p.enc_counts), ...
           'enc_out_raw', mod(floor(mod(q, 2 * pi) / (2 * pi) * p.out_enc_counts), p.out_enc_counts), ...
           'enc_valid', true, 'vbus', vbus, 'temp_c', x(5));
end
