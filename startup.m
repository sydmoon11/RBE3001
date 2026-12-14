% Automatically configure the RBE 3001 project environment.

project_root = fileparts(mfilename('fullpath'));

run(fullfile(project_root, 'setup_project.m'));

clear project_root