function setup()
% setup — install C28DAQ on this machine.
%
% Run once after copying the C28DAQ folder to a new computer:
%   >> cd path/to/C28DAQ
%   >> setup
%
% Adds this folder to the MATLAB path permanently and prints the values
% currently in config.m. Edit config.m before calling c28daq().

thisFolder = fileparts(mfilename('fullpath'));
addpath(thisFolder);
status = savepath;
if status ~= 0
    warning('savepath failed (status %d). The path is added for this session only.', status);
else
    fprintf('C28DAQ added to MATLAB path: %s\n', thisFolder);
end

% Sanity-check config.m
cfg = config();
fprintf('\nCurrent config.m values:\n');
fprintf('  DSS_PATH     : %s\n', cfg.DSS_PATH);
fprintf('  PROJECT_PATH : %s\n', cfg.PROJECT_PATH);
fprintf('  COM_PORT     : %s\n', cfg.COM_PORT);
fprintf('  BAUD_RATE    : %d\n', cfg.BAUD_RATE);

problems = {};
if ~isfolder(cfg.DSS_PATH)
    problems{end+1} = sprintf('DSS_PATH does not exist: %s', cfg.DSS_PATH);
end
if ~isfolder(cfg.PROJECT_PATH)
    problems{end+1} = sprintf('PROJECT_PATH does not exist: %s', cfg.PROJECT_PATH);
end
if isempty(serialportlist)
    problems{end+1} = 'No serial ports detected. Plug in the LaunchPad USB cable.';
elseif ~ismember(cfg.COM_PORT, serialportlist)
    problems{end+1} = sprintf('COM_PORT %s not in serialportlist. Available: %s', ...
        cfg.COM_PORT, strjoin(serialportlist, ', '));
end

if isempty(problems)
    fprintf('\nAll checks passed. Run c28daq() to start.\n');
else
    fprintf('\nSetup found problems — edit config.m to fix:\n');
    for i = 1:numel(problems)
        fprintf('  - %s\n', problems{i});
    end
end
end
