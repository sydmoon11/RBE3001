clear;
clc;

%% RBE 3001 - Select Compatible TrajGenerator
% Finds the TrajGenerator implementation that supports:
% cubic_traj(self, q0, qf, t0, tf, ...)
% and places its folder at the front of the MATLAB path.

repo_root = pwd;
candidate_files = dir(fullfile(repo_root, '**', 'TrajGenerator.m'));

fprintf('\n============================================================\n');
fprintf('TRAJGENERATOR PATH CHECK\n');
fprintf('============================================================\n');

assert(~isempty(candidate_files), 'No TrajGenerator.m files were found under the current repository.');

compatible_file = "";
compatible_folder = "";

for file_index = 1:numel(candidate_files)
    candidate_path = fullfile(candidate_files(file_index).folder, candidate_files(file_index).name);
    file_text = fileread(candidate_path);

    is_new_api = contains(file_text, 'cubic_traj(self, q0, qf, t0, tf');

    if is_new_api
        api_label = "NEW API";
        compatible_file = string(candidate_path);
        compatible_folder = string(candidate_files(file_index).folder);
    else
        api_label = "OLD API";
    end

    fprintf('%s\n', candidate_path);
    fprintf('   %s\n', api_label);
end

assert(strlength(compatible_file) > 0, 'No TrajGenerator.m with the four-argument instance API was found.');

fprintf('\nSelected compatible TrajGenerator:\n%s\n', compatible_file);

addpath(compatible_folder, '-begin');
rehash path;

fprintf('\nMATLAB currently resolves TrajGenerator to:\n');
disp(which('TrajGenerator', '-all'));

fprintf('\nExpected first result:\n%s\n', compatible_file);
fprintf('\nIf the first result matches, rerun SIM_run_lab6_pickup_v4.\n');
