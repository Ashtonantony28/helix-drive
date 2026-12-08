function mdl = build_ctrl_model()
%BUILD_CTRL_MODEL Author matlab/out/helix_drive_ctrl.slx: the controller alone, as a code-generation unit.
%   Inports meas[7] and cmd[8] -> Controller (same MATLAB Function body as helix_drive.slx) -> Outports
%   pwm_en, duty[3], telem[6]. Fixed-step discrete at Ts, so the generated step function is the 20 kHz tick that
%   drivectl's dc_drive_step() implements by hand in firmware/lib/drivectl (ADR 0003).
root = setup_paths();
outdir = fullfile(root, 'out');
if ~exist(outdir, 'dir'), mkdir(outdir); end
mdl = 'helix_drive_ctrl';
if bdIsLoaded(mdl), close_system(mdl, 0); end
new_system(mdl);
p = drive_params();
hws = get_param(mdl, 'ModelWorkspace');
hws.assignin('p', p);
hws.assignin('Ts', p.ts);
set_param(mdl, 'SolverType', 'Fixed-step', 'Solver', 'FixedStepDiscrete', 'FixedStep', num2str(p.ts, 17), ...
          'StopTime', '1', 'SaveOutput', 'on', 'SaveFormat', 'Dataset', 'SaveTime', 'off', ...
          'ReturnWorkspaceOutputs', 'on');

add_block('simulink/Sources/In1', [mdl '/meas'], 'Position', [30 40 60 54]);
set_param([mdl '/meas'], 'PortDimensions', '7', 'SampleTime', 'Ts');
add_block('simulink/Sources/In1', [mdl '/cmd'], 'Position', [30 100 60 114]);
set_param([mdl '/cmd'], 'PortDimensions', '8', 'SampleTime', 'Ts');
add_mfb([mdl '/Controller'], fullfile(root, 'blocks', 'drivectl_block.m'), [140 30 300 130], {'p'});
add_block('simulink/Sinks/Out1', [mdl '/pwm_en'], 'Position', [380 40 410 54]);
add_block('simulink/Sinks/Out1', [mdl '/duty'], 'Position', [380 80 410 94]);
add_block('simulink/Sinks/Out1', [mdl '/telem'], 'Position', [380 120 410 134]);
add_line(mdl, 'meas/1', 'Controller/1', 'autorouting', 'on');
add_line(mdl, 'cmd/1', 'Controller/2', 'autorouting', 'on');
add_line(mdl, 'Controller/1', 'pwm_en/1', 'autorouting', 'on');
add_line(mdl, 'Controller/2', 'duty/1', 'autorouting', 'on');
add_line(mdl, 'Controller/3', 'telem/1', 'autorouting', 'on');
save_system(mdl, fullfile(outdir, [mdl '.slx']));
fprintf('built %s\n', fullfile(outdir, [mdl '.slx']));
end
