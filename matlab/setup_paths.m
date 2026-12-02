function root = setup_paths()
%SETUP_PATHS Add the Helix Drive MATLAB folders to the path; returns the matlab/ folder.
root = fileparts(mfilename('fullpath'));
addpath(root, fullfile(root, 'ctrl'), fullfile(root, 'plant'), fullfile(root, 'blocks'), fullfile(root, 'sim'));
end
