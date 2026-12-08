function mdl = build_model(varargin)
%BUILD_MODEL Author matlab/out/helix_drive.slx from scratch (ADR 0003: the .slx is generated, never edited by hand).
%
%   Top level:  Commands (From Workspace) -> Controller -> PWM delay (Unit Delay) -> Plant -> Sensors (ZOH at Ts)
%               -> back to the Controller. Logging: telem and plant state to the workspace.
%   Controller: MATLAB Function block running blocks/drivectl_block.m (the drivectl port), discrete at Ts.
%   Plant:      MATLAB Function block (derivatives, blocks/plant_deriv_block.m) feeding two integrators: currents
%               (level reset while the bridge is off) and mechanics/thermal.
%   Solver:     ode4 at Ts/substeps (Ts/4), i.e. exactly the RK4 with 4 substeps used by the Python twin.
%
%   Parameters come from drive_params.m / plant_params.m (generated from spec/drive.yaml) via the model workspace.
%   Usage:  build_model;  out = sim('helix_drive');   (run_mil.m does both and checks the result)
root = setup_paths();
outdir = fullfile(root, 'out');
if ~exist(outdir, 'dir'), mkdir(outdir); end
mdl = 'helix_drive';
if bdIsLoaded(mdl), close_system(mdl, 0); end
new_system(mdl);

p = drive_params();
pm = plant_params();
hws = get_param(mdl, 'ModelWorkspace');
hws.assignin('p', p);
hws.assignin('pm', pm);
hws.assignin('Ts', p.ts);
hws.assignin('q0', -pi / 2);

set_param(mdl, 'SolverType', 'Fixed-step', 'Solver', 'ode4', 'FixedStep', num2str(p.ts / pm.substeps, 17), 'StopTime', '2', ...
          'SaveOutput', 'off', 'SaveTime', 'off', 'ReturnWorkspaceOutputs', 'on');

% ---- commands ----
add_block('simulink/Sources/From Workspace', [mdl '/Commands'], 'Position', [30 40 130 80]);
set_param([mdl '/Commands'], 'VariableName', 'cmd_in', 'SampleTime', 'Ts', 'Interpolate', 'off', ...
          'OutputAfterFinalValue', 'Holding final value');

% ---- controller ----
ctrl = [mdl '/Controller'];
add_mfb(ctrl, fullfile(root, 'blocks', 'drivectl_block.m'), [220 30 360 150], {'p'});

% ---- PWM update delay (duty computed at tick k acts during tick k+1, ADR 0001) ----
add_block('simulink/Discrete/Unit Delay', [mdl '/PWM enable delay'], 'Position', [420 40 460 80]);
set_param([mdl '/PWM enable delay'], 'InitialCondition', '0', 'SampleTime', 'Ts');
add_block('simulink/Discrete/Unit Delay', [mdl '/Duty delay'], 'Position', [420 100 460 140]);
set_param([mdl '/Duty delay'], 'InitialCondition', '0.5', 'SampleTime', 'Ts');

% ---- plant ----
plant = [mdl '/Plant'];
add_block('simulink/Ports & Subsystems/Subsystem', plant, 'Position', [520 30 680 170]);
delete_line(plant, 'In1/1', 'Out1/1');
delete_block([plant '/In1']);
delete_block([plant '/Out1']);
add_block('simulink/Sources/In1', [plant '/duty'], 'Position', [20 40 50 54]);
add_block('simulink/Sources/In1', [plant '/pwm_en'], 'Position', [20 100 50 114]);
add_block('simulink/Sources/Constant', [plant '/tau_ext'], 'Position', [20 160 60 180]);
set_param([plant '/tau_ext'], 'Value', '0');
add_mfb([plant '/derivatives'], fullfile(root, 'blocks', 'plant_deriv_block.m'), [120 30 260 190], {'p', 'pm'});
add_block('simulink/Signal Routing/Demux', [plant '/split'], 'Position', [300 40 305 180]);
set_param([plant '/split'], 'Outputs', '[2 3]');
add_block('simulink/Continuous/Integrator', [plant '/currents'], 'Position', [360 40 400 80]);
set_param([plant '/currents'], 'InitialCondition', '[0; 0]', 'ExternalReset', 'level');
add_block('simulink/Logic and Bit Operations/Logical Operator', [plant '/bridge off'], 'Position', [300 220 330 240]);
set_param([plant '/bridge off'], 'Operator', 'NOT', 'Inputs', '1');
add_block('simulink/Continuous/Integrator', [plant '/mechanics'], 'Position', [360 130 400 170]);
set_param([plant '/mechanics'], 'InitialCondition', '[0; q0 * p.ratio; pm.ambient]');
add_block('simulink/Signal Routing/Mux', [plant '/state'], 'Position', [450 40 455 180]);
set_param([plant '/state'], 'Inputs', '2');
add_block('simulink/Sinks/Out1', [plant '/x'], 'Position', [500 100 530 114]);
add_line(plant, 'derivatives/1', 'split/1', 'autorouting', 'on');
add_line(plant, 'split/1', 'currents/1', 'autorouting', 'on');
add_line(plant, 'split/2', 'mechanics/1', 'autorouting', 'on');
add_line(plant, 'pwm_en/1', 'bridge off/1', 'autorouting', 'on');
add_line(plant, 'bridge off/1', 'currents/2', 'autorouting', 'on');
add_line(plant, 'currents/1', 'state/1', 'autorouting', 'on');
add_line(plant, 'mechanics/1', 'state/2', 'autorouting', 'on');
add_line(plant, 'state/1', 'x/1', 'autorouting', 'on');
add_line(plant, 'state/1', 'derivatives/1', 'autorouting', 'on');
add_line(plant, 'duty/1', 'derivatives/2', 'autorouting', 'on');
add_line(plant, 'pwm_en/1', 'derivatives/3', 'autorouting', 'on');
add_line(plant, 'tau_ext/1', 'derivatives/4', 'autorouting', 'on');

% ---- sensors (sampled at the current-loop rate) ----
add_block('simulink/Discrete/Zero-Order Hold', [mdl '/ADC sample'], 'Position', [740 80 780 120]);
set_param([mdl '/ADC sample'], 'SampleTime', 'Ts');
add_mfb([mdl '/Sensors'], fullfile(root, 'blocks', 'sensors_block.m'), [820 70 940 130], {'p', 'pm'});

% ---- logging ----
add_block('simulink/Sinks/To Workspace', [mdl '/log telem'], 'Position', [420 200 500 230]);
set_param([mdl '/log telem'], 'VariableName', 'telem', 'SaveFormat', 'Array', 'SampleTime', 'Ts');
add_block('simulink/Sinks/To Workspace', [mdl '/log x'], 'Position', [740 200 820 230]);
set_param([mdl '/log x'], 'VariableName', 'x', 'SaveFormat', 'Array', 'SampleTime', 'Ts');

% ---- wiring ----
add_line(mdl, 'Sensors/1', 'Controller/1', 'autorouting', 'on');
add_line(mdl, 'Commands/1', 'Controller/2', 'autorouting', 'on');
add_line(mdl, 'Controller/1', 'PWM enable delay/1', 'autorouting', 'on');
add_line(mdl, 'Controller/2', 'Duty delay/1', 'autorouting', 'on');
add_line(mdl, 'Controller/3', 'log telem/1', 'autorouting', 'on');
add_line(mdl, 'Duty delay/1', 'Plant/1', 'autorouting', 'on');
add_line(mdl, 'PWM enable delay/1', 'Plant/2', 'autorouting', 'on');
add_line(mdl, 'Plant/1', 'ADC sample/1', 'autorouting', 'on');
add_line(mdl, 'Plant/1', 'log x/1', 'autorouting', 'on');
add_line(mdl, 'ADC sample/1', 'Sensors/1', 'autorouting', 'on');

save_system(mdl, fullfile(outdir, [mdl '.slx']));
fprintf('built %s\n', fullfile(outdir, [mdl '.slx']));
end
