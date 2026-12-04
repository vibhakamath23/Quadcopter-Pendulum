function projRoot = setup_paths()
% SETUP_PATHS  Add the project's subfolders to the MATLAB path and return the project folder.
%   Models (.slx), controller/parameter .mat files and helper functions (plot_lin_sys,
%   dronePendulumSimulation, ...) then resolve from any working folder.
%   Scripts load/save .mat files with explicit paths built from projRoot, e.g.
%       load(fullfile(projRoot, 'Parameters', 'parameters.mat'))
projRoot = fileparts(mfilename('fullpath'));
folders = {'Controllers', 'Models', 'Parameters', 'Testing Scripts', 'Visualization'};
for i = 1:numel(folders)
    addpath(fullfile(projRoot, folders{i}));
end
end
