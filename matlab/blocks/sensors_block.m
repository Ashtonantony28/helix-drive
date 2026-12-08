function meas = sensors_block(x, p, pm)
%SENSORS_BLOCK Body of the Simulink "Sensors" MATLAB Function block (sampled at Ts by a Zero-Order Hold).
m = plant_sense(x, p.vbus_nom, p, pm);
meas = [m.adc_a; m.adc_b; m.enc_raw; m.enc_out_raw; double(m.enc_valid); m.vbus; m.temp_c];
end
