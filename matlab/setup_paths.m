function root = setup_paths()
%SETUP_PATHS Add the Helix Drive MATLAB folders to the path; returns the matlab/ folder.
root = fileparts(mfilename('fullpath'));
addpath(root, fullfile(root, 'ctrl'), fullfile(root, 'plant'), fullfile(root, 'blocks'), fullfile(root, 'sim'));
% Simulink caches, slprj and SIL builds go to matlab/out, not wherever the user's current folder is.
if exist('OCTAVE_VERSION', 'builtin') == 0 && exist('Simulink.fileGenControl', 'class') == 8
    out = fullfile(root, 'out');
    if ~exist(out, 'dir'), mkdir(out); end
    Simulink.fileGenControl('set', 'CacheFolder', out, 'CodeGenFolder', out, 'createDir', true);
end
end
