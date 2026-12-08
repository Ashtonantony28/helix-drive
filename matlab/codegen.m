function info = codegen()
%CODEGEN Generate C for the controller model (helix_drive_ctrl) for an ARM Cortex-M target.
%   Uses Embedded Coder (ert.tlc) when licensed, otherwise Simulink Coder (grt.tlc); code only, no compile.
%   Output lands in matlab/out/codegen/. The generated step function is a second implementation of the same
%   controller next to the hand-written drivectl C; back2back.m compares it (SIL) to the shared vectors.
root = setup_paths();
mdl = build_ctrl_model();
load_system(fullfile(root, 'out', [mdl '.slx']));
cg = fullfile(root, 'out', 'codegen');
if ~exist(cg, 'dir'), mkdir(cg); end
has_ec = license('test', 'RTW_Embedded_Coder');
has_sc = license('test', 'Real-Time_Workshop');
if ~has_sc
    error('codegen:license', 'Simulink Coder is not licensed here; MATLAB Online with the Queen''s licence has it.');
end
tlc = 'grt.tlc';
if has_ec, tlc = 'ert.tlc'; end
set_param(mdl, 'SystemTargetFile', tlc, 'TargetLang', 'C', 'GenCodeOnly', 'on', 'GenerateReport', 'off', ...
          'ProdHWDeviceType', 'ARM Compatible->ARM Cortex-M');
cfg = Simulink.fileGenControl('getConfig');
old = {cfg.CodeGenFolder, cfg.CacheFolder};
cleanup = onCleanup(@() Simulink.fileGenControl('set', 'CodeGenFolder', old{1}, 'CacheFolder', old{2}));
Simulink.fileGenControl('set', 'CodeGenFolder', cg, 'CacheFolder', cg, 'createDir', true);
slbuild(mdl);
d = dir(fullfile(cg, '**', [mdl '.c']));
info.target = tlc;
info.source = fullfile(d(1).folder, d(1).name);
txt = fileread(info.source);
info.lines = numel(strfind(txt, newline));
fprintf('codegen (%s): %s, %d lines\n', tlc, info.source, info.lines);
end
