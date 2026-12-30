%% startup.m - add the project folders to the MATLAB path
root = fileparts(mfilename('fullpath'));
sub = {'common','data', ...
    fullfile('longitudinal','design'), fullfile('longitudinal','models'), fullfile('longitudinal','xplane'), ...
    fullfile('lateral','design'), fullfile('lateral','models'), fullfile('lateral','xplane')};
for k = 1:numel(sub)
    addpath(fullfile(root, sub{k}));
end
clear root sub k
