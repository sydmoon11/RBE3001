% RBE 3001 Team 1-10 project setup

project_root = fileparts(mfilename('fullpath'));
rbe3001_root = fileparts(project_root);

dynamixel_root = fullfile(rbe3001_root, 'DynamixelSDK');

% Verify required folders exist
assert( ...
    isfolder(fullfile(project_root, 'src')), ...
    'Project src directory could not be found.' ...
);

assert( ...
    isfolder(dynamixel_root), ...
    ['DynamixelSDK could not be found. Expected location:' newline ...
     dynamixel_root] ...
);

% Team source files
addpath(genpath(fullfile(project_root, 'src')));

% Dynamixel MATLAB API
addpath(genpath(fullfile(dynamixel_root, 'matlab')));

% Dynamixel C headers
addpath(genpath(fullfile(dynamixel_root, 'c', 'include')));

% Dynamixel Linux shared library
dynamixel_library_path = fullfile( ...
    dynamixel_root, ...
    'c', ...
    'build', ...
    'linux64' ...
);

addpath(dynamixel_library_path);

rehash;

fprintf('RBE 3001 Team 1-10 environment loaded.\n');
fprintf('Project: %s\n', project_root);
fprintf('DynamixelSDK: %s\n', dynamixel_root);

clear project_root
clear rbe3001_root
clear dynamixel_root
clear dynamixel_library_path